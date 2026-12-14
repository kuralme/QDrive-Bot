#ifdef __USAGE
%C - Read 115200 8N1 telemetry and stream velocity commands to a serial device

Usage:
  %C [device] [linear_x] [angular_z]
    device     Serial device path (default: /dev/ser1)
    linear_x   Target linear x velocity in m/s (default: 0.0)
    angular_z  Target angular z velocity in rad/s (default: 0.0)
#endif

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define DEFAULT_DEV "/dev/ser1"
#define LINE_BUF_SIZE 512
#define READ_BUF_SIZE 4096
#define CMD_BUF_SIZE 96
#define BAUD_RATE 115200
#define TX_PERIOD_MS 50

typedef struct {
    int fd;
    pthread_mutex_t state_mtx;
    pthread_mutex_t write_mtx;
    float linear_x;
    float angular_z;
    volatile sig_atomic_t running;
} bridge_ctx_t;

static bridge_ctx_t g_ctx = {
    .fd = -1,
    .state_mtx = PTHREAD_MUTEX_INITIALIZER,
    .write_mtx = PTHREAD_MUTEX_INITIALIZER,
    .linear_x = 0.0F,
    .angular_z = 0.0F,
    .running = 1,
};

static void on_signal(int sig) {
    (void)sig;
    g_ctx.running = 0;
}

static int configure_serial(int fd, speed_t baud) {
    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) {
        perror("tcgetattr");
        return -1;
    }

    cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD | CS8);
    tio.c_cflag &= ~(PARENB | CSTOPB | IHFLOW | OHFLOW);
    tio.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR);

    tio.c_cc[VMIN] = 1;
    tio.c_cc[VTIME] = 0;

    if (cfsetispeed(&tio, baud) != 0 || cfsetospeed(&tio, baud) != 0) {
        perror("cfsetispeed/cfsetospeed");
        return -1;
    }

    if (tcflush(fd, TCIOFLUSH) != 0) {
        perror("tcflush");
        return -1;
    }

    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        perror("tcsetattr");
        return -1;
    }

    return 0;
}

static int write_all(int fd, pthread_mutex_t *write_mtx, const char *buf, size_t len) {
    pthread_mutex_lock(write_mtx);
    size_t total = 0;
    while (total < len) {
        ssize_t written = write(fd, buf + total, len - total);
        if (written < 0) {
            if (errno == EINTR) {
                continue;
            }
            perror("write");
            pthread_mutex_unlock(write_mtx);
            return -1;
        }
        total += (size_t)written;
    }
    pthread_mutex_unlock(write_mtx);
    return 0;
}

static int send_velocity_cmd(bridge_ctx_t *ctx, float vx, float wz) {
    char cmd[CMD_BUF_SIZE];
    int n = snprintf(cmd, sizeof(cmd), "C,%.6f,%.6f\n", (double)vx, (double)wz);
    if (n < 0 || (size_t)n >= sizeof(cmd)) {
        fprintf(stderr, "Failed to format velocity command\n");
        return -1;
    }
    return write_all(ctx->fd, &ctx->write_mtx, cmd, (size_t)n);
}

static void *tx_thread_fn(void *arg) {
    bridge_ctx_t *ctx = (bridge_ctx_t *)arg;
    struct timespec ts = {
        .tv_sec = TX_PERIOD_MS / 1000,
        .tv_nsec = (TX_PERIOD_MS % 1000) * 1000000L,
    };

    while (ctx->running) {
        pthread_mutex_lock(&ctx->state_mtx);
        float vx = ctx->linear_x;
        float wz = ctx->angular_z;
        pthread_mutex_unlock(&ctx->state_mtx);

        if (send_velocity_cmd(ctx, vx, wz) != 0) {
            break;
        }

        struct timespec rem = ts;
        while (ctx->running && nanosleep(&rem, &rem) != 0) {
            if (errno != EINTR) {
                perror("nanosleep");
                return NULL;
            }
        }
    }
    return NULL;
}

int main(int argc, char *argv[]) {
    const char *dev = (argc > 1) ? argv[1] : DEFAULT_DEV;
    float init_vx = (argc > 2) ? strtof(argv[2], NULL) : 0.0F;
    float init_wz = (argc > 3) ? strtof(argv[3], NULL) : 0.0F;

    pthread_mutex_lock(&g_ctx.state_mtx);
    g_ctx.linear_x = init_vx;
    g_ctx.angular_z = init_wz;
    pthread_mutex_unlock(&g_ctx.state_mtx);

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    g_ctx.fd = open(dev, O_RDWR | O_NOCTTY);
    if (g_ctx.fd < 0) {
        fprintf(stderr, "Failed to open %s: %s\n", dev, strerror(errno));
        return EXIT_FAILURE;
    }

    if (configure_serial(g_ctx.fd, BAUD_RATE) != 0) {
        close(g_ctx.fd);
        return EXIT_FAILURE;
    }

    pthread_t tx_tid;
    if (pthread_create(&tx_tid, NULL, tx_thread_fn, &g_ctx) != 0) {
        perror("pthread_create");
        close(g_ctx.fd);
        return EXIT_FAILURE;
    }

    char line[LINE_BUF_SIZE];
    size_t line_len = 0;
    bool discard = false;
    char rx_buf[READ_BUF_SIZE];

    fprintf(stderr, "Bridge active on %s (%d 8N1), cmd_vel=(%.3f, %.3f) at %d ms\n",
            dev, BAUD_RATE, (double)init_vx, (double)init_wz, TX_PERIOD_MS);

    while (g_ctx.running) {
        ssize_t n = read(g_ctx.fd, rx_buf, sizeof(rx_buf));
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            perror("read");
            g_ctx.running = 0;
            break;
        }
        if (n == 0) {
            continue;
        }

        for (ssize_t i = 0; i < n; ++i) {
            char c = rx_buf[i];
            if (c == '\n') {
                if (discard) {
                    discard = false;
                    line_len = 0;
                    fprintf(stderr, "[warn] dropped overlong line\n");
                    continue;
                }
                if (line_len > 0 && line[line_len - 1] == '\r') {
                    --line_len;
                }
                line[line_len] = '\0';
                printf("%s\n", line);
                fflush(stdout);
                line_len = 0;
            } else if (!discard) {
                if (line_len < sizeof(line) - 1) {
                    line[line_len++] = c;
                } else {
                    discard = true;
                    line_len = 0;
                }
            }
        }
    }

    pthread_join(tx_tid, NULL);

    /* Send a zero velocity command on shutdown so the ESP32 setpoint is cleared. */
    (void)send_velocity_cmd(&g_ctx, 0.0F, 0.0F);
    close(g_ctx.fd);
    return EXIT_SUCCESS;
}