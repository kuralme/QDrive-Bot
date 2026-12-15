#ifndef ESP32_SERIAL_H
#define ESP32_SERIAL_H

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ESP32_DEFAULT_DEV     "/dev/ser1"
#define ESP32_BAUD_RATE       B115200
#define ESP32_CMD_BUF_SIZE    96
#define ESP32_LINE_BUF_SIZE   512
#define ESP32_READ_BUF_SIZE   4096

typedef struct {
    int fd;
    pthread_mutex_t write_mtx;
} esp32_serial_t;

static inline int esp32_serial_init(esp32_serial_t *s) {
    if (!s) {
        return -1;
    }
    s->fd = -1;
    return pthread_mutex_init(&s->write_mtx, NULL);
}

static inline void esp32_serial_destroy(esp32_serial_t *s) {
    if (!s) {
        return;
    }
    if (s->fd >= 0) {
        close(s->fd);
        s->fd = -1;
    }
    pthread_mutex_destroy(&s->write_mtx);
}

static inline int esp32_serial_configure(int fd, speed_t baud) {
    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) {
        perror("tcgetattr");
        return -1;
    }

    cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD | CS8);
    tio.c_cflag &= ~(PARENB | CSTOPB | IHFLOW | OHFLOW);
    tio.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 1; /* 100 ms read timeout for non-blocking poll loops */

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

static inline int esp32_serial_open(esp32_serial_t *s, const char *dev) {
    if (!s || !dev) {
        return -1;
    }
    s->fd = open(dev, O_RDWR | O_NOCTTY);
    if (s->fd < 0) {
        fprintf(stderr, "Failed to open %s: %s\n", dev, strerror(errno));
        return -1;
    }
    if (esp32_serial_configure(s->fd, ESP32_BAUD_RATE) != 0) {
        close(s->fd);
        s->fd = -1;
        return -1;
    }
    return 0;
}

static inline int esp32_serial_write_all(esp32_serial_t *s, const char *buf, size_t len) {
    if (!s || s->fd < 0 || !buf) {
        return -1;
    }
    pthread_mutex_lock(&s->write_mtx);
    size_t total = 0;
    while (total < len) {
        ssize_t written = write(s->fd, buf + total, len - total);
        if (written < 0) {
            if (errno == EINTR) {
                continue;
            }
            perror("write");
            pthread_mutex_unlock(&s->write_mtx);
            return -1;
        }
        total += (size_t)written;
    }
    pthread_mutex_unlock(&s->write_mtx);
    return 0;
}

static inline int esp32_send_velocity(esp32_serial_t *s, float vx, float wz) {
    char cmd[ESP32_CMD_BUF_SIZE];
    int n = snprintf(cmd, sizeof(cmd), "C,%.6f,%.6f\n", (double)vx, (double)wz);
    if (n < 0 || (size_t)n >= sizeof(cmd)) {
        fprintf(stderr, "Failed to format velocity command\n");
        return -1;
    }
    return esp32_serial_write_all(s, cmd, (size_t)n);
}

static inline int esp32_send_reset(esp32_serial_t *s) {
    static const char reset_cmd[] = "R\n";
    return esp32_serial_write_all(s, reset_cmd, sizeof(reset_cmd) - 1);
}

#ifdef __cplusplus
}
#endif

#endif /* ESP32_SERIAL_H */