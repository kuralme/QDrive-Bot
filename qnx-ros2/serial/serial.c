#ifdef __USAGE
%C - Read and print 115200 8N1 lines from a QNX serial device

Usage:
  %C [device]
    device   Serial device path (default: /dev/ser1)
#endif

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#define DEFAULT_DEV "/dev/ser1"
#define LINE_BUF_SIZE 512
#define READ_BUF_SIZE 4096

static volatile sig_atomic_t g_running = 1;

static void on_signal(int sig) {
    (void)sig;
    g_running = 0;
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

    /* Return after up to 100 ms when no bytes arrive so signals stay responsive. */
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

int main(int argc, char *argv[]) {
    const char *dev = (argc > 1) ? argv[1] : DEFAULT_DEV;

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    int fd = open(dev, O_RDWR | O_NOCTTY);
    if (fd < 0) {
        fprintf(stderr, "Failed to open %s: %s\n", dev, strerror(errno));
        return EXIT_FAILURE;
    }

    if (configure_serial(fd, 115200) != 0) {
        close(fd);
        return EXIT_FAILURE;
    }

    char line[LINE_BUF_SIZE];
    size_t line_len = 0;
    bool discard = false;
    char rx_buf[READ_BUF_SIZE];

    fprintf(stderr, "Listening on %s at 115200 8N1 (Ctrl+C to stop)...\n", dev);

    while (g_running) {
        ssize_t n = read(fd, rx_buf, sizeof(rx_buf));
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            perror("read");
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

    close(fd);
    return EXIT_SUCCESS;
}