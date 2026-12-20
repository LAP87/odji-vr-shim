// SPDX-License-Identifier: MIT
/*
 * gfly_shim — root userspace G2 head-tracking helper for odji-vr-shim.
 *
 * Tails /blackbox/gls_flyctrl/GFLY*.DAT, decodes 0x4A4D IMU records and
 * serves newline-delimited Q pose lines over a localhost TCP port (for use
 * with `adb forward tcp:<port> tcp:<port>`). Requires root to read the log.
 *
 * Build (NDK): aarch64-linux-android28-clang -O2 -o gfly_shim gfly_shim.c -lm
 * Run (G2 root shell): /data/local/tmp/odji-ht/gfly_shim 39531 0
 * Host: adb forward tcp:39531 tcp:39531
 *       python3 -m odji_vr_shim g2 --g2-port 39531
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

static const uint8_t crc_hdr_tab[256] = { 0x00, 0x5e, 0xbc, 0xe2, 0x61, 0x3f, 0xdd, 0x83, 0xc2, 0x9c, 0x7e, 0x20, 0xa3, 0xfd, 0x1f, 0x41, 0x9d, 0xc3, 0x21, 0x7f, 0xfc, 0xa2, 0x40, 0x1e, 0x5f, 0x01, 0xe3, 0xbd, 0x3e, 0x60, 0x82, 0xdc, 0x23, 0x7d, 0x9f, 0xc1, 0x42, 0x1c, 0xfe, 0xa0, 0xe1, 0xbf, 0x5d, 0x03, 0x80, 0xde, 0x3c, 0x62, 0xbe, 0xe0, 0x02, 0x5c, 0xdf, 0x81, 0x63, 0x3d, 0x7c, 0x22, 0xc0, 0x9e, 0x1d, 0x43, 0xa1, 0xff, 0x46, 0x18, 0xfa, 0xa4, 0x27, 0x79, 0x9b, 0xc5, 0x84, 0xda, 0x38, 0x66, 0xe5, 0xbb, 0x59, 0x07, 0xdb, 0x85, 0x67, 0x39, 0xba, 0xe4, 0x06, 0x58, 0x19, 0x47, 0xa5, 0xfb, 0x78, 0x26, 0xc4, 0x9a, 0x65, 0x3b, 0xd9, 0x87, 0x04, 0x5a, 0xb8, 0xe6, 0xa7, 0xf9, 0x1b, 0x45, 0xc6, 0x98, 0x7a, 0x24, 0xf8, 0xa6, 0x44, 0x1a, 0x99, 0xc7, 0x25, 0x7b, 0x3a, 0x64, 0x86, 0xd8, 0x5b, 0x05, 0xe7, 0xb9, 0x8c, 0xd2, 0x30, 0x6e, 0xed, 0xb3, 0x51, 0x0f, 0x4e, 0x10, 0xf2, 0xac, 0x2f, 0x71, 0x93, 0xcd, 0x11, 0x4f, 0xad, 0xf3, 0x70, 0x2e, 0xcc, 0x92, 0xd3, 0x8d, 0x6f, 0x31, 0xb2, 0xec, 0x0e, 0x50, 0xaf, 0xf1, 0x13, 0x4d, 0xce, 0x90, 0x72, 0x2c, 0x6d, 0x33, 0xd1, 0x8f, 0x0c, 0x52, 0xb0, 0xee, 0x32, 0x6c, 0x8e, 0xd0, 0x53, 0x0d, 0xef, 0xb1, 0xf0, 0xae, 0x4c, 0x12, 0x91, 0xcf, 0x2d, 0x73, 0xca, 0x94, 0x76, 0x28, 0xab, 0xf5, 0x17, 0x49, 0x08, 0x56, 0xb4, 0xea, 0x69, 0x37, 0xd5, 0x8b, 0x57, 0x09, 0xeb, 0xb5, 0x36, 0x68, 0x8a, 0xd4, 0x95, 0xcb, 0x29, 0x77, 0xf4, 0xaa, 0x48, 0x16, 0xe9, 0xb7, 0x55, 0x0b, 0x88, 0xd6, 0x34, 0x6a, 0x2b, 0x75, 0x97, 0xc9, 0x4a, 0x14, 0xf6, 0xa8, 0x74, 0x2a, 0xc8, 0x96, 0x15, 0x4b, 0xa9, 0xf7, 0xb6, 0xe8, 0x0a, 0x54, 0xd7, 0x89, 0x6b, 0x35 };
static const uint16_t crc16_tab[256] = { 0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf, 0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c, 0xdbe5, 0xe97e, 0xf8f7, 0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e, 0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876, 0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af, 0x4434, 0x55bd, 0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5, 0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c, 0xbdcb, 0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974, 0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb, 0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3, 0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a, 0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72, 0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9, 0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1, 0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738, 0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70, 0x8408, 0x9581, 0xa71a, 0xb693, 0xc22c, 0xd3a5, 0xe13e, 0xf0b7, 0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff, 0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036, 0x18c1, 0x0948, 0x3bd3, 0x2a5a, 0x5ee5, 0x4f6c, 0x7df7, 0x6c7e, 0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5, 0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd, 0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226, 0xd0bd, 0xc134, 0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c, 0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3, 0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb, 0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232, 0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a, 0xe70e, 0xf687, 0xc41c, 0xd595, 0xa12a, 0xb0a3, 0x8238, 0x93b1, 0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9, 0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330, 0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78 };

static uint8_t crc_hdr(const uint8_t *p, int n) {
    uint8_t c = 0x77;
    for (int i=0;i<n;i++) c = crc_hdr_tab[c ^ p[i]];
    return c;
}
static uint16_t crc16(const uint8_t *p, int n) {
    uint16_t c = 0x3692;
    for (int i=0;i<n;i++) c = (uint16_t)((c >> 8) ^ crc16_tab[(c ^ p[i]) & 0xff]);
    return c;
}
static uint16_t rdu16(const uint8_t *p){ return (uint16_t)(p[0] | (p[1]<<8)); }
static uint32_t rdu32(const uint8_t *p){ return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static float rdf32(const uint8_t *p){ union { uint32_t u; float f; } v; v.u=rdu32(p); return v.f; }

static void euler_deg(float w,float x,float y,float z,double *roll,double *pitch,double *yaw){
    double sinr_cosp = 2.0*(w*x + y*z);
    double cosr_cosp = 1.0 - 2.0*(x*x + y*y);
    *roll = atan2(sinr_cosp, cosr_cosp) * 180.0 / M_PI;
    double sinp = 2.0*(w*y - z*x);
    if (sinp > 1.0) sinp = 1.0; else if (sinp < -1.0) sinp = -1.0;
    *pitch = asin(sinp) * 180.0 / M_PI;
    double siny_cosp = 2.0*(w*z + x*y);
    double cosy_cosp = 1.0 - 2.0*(y*y + z*z);
    *yaw = atan2(siny_cosp, cosy_cosp) * 180.0 / M_PI;
}

static int read_latest_index(void) {
    FILE *f = fopen("/blackbox/gls_flyctrl/latest", "r");
    if (!f) return -1;
    int idx = -1;
    if (fscanf(f, "%d", &idx) != 1) idx = -1;
    fclose(f);
    return idx;
}

int main(int argc, char **argv) {
    int port = argc > 1 ? atoi(argv[1]) : 39531;
    int max_sec = argc > 2 ? atoi(argv[2]) : 0;
    int srv = socket(AF_INET, SOCK_STREAM, 0);
    if (srv < 0) { perror("socket"); return 1; }
    int one = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons((uint16_t)port);
    if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) < 0) { perror("bind"); return 1; }
    if (listen(srv, 2) < 0) { perror("listen"); return 1; }
    fcntl(srv, F_SETFL, O_NONBLOCK);

    int client = -1;
    int fd = -1;
    int cur_idx = -1;
    uint8_t buf[131072];
    size_t len = 0;
    time_t t0 = time(NULL);
    time_t last_check = 0;
    char line[256];
    setvbuf(stdout, NULL, _IOLBF, 0);

    for (;;) {
        if (max_sec && time(NULL) - t0 >= max_sec) break;

        if (client < 0) {
            int c = accept(srv, NULL, NULL);
            if (c >= 0) {
                fcntl(c, F_SETFL, O_NONBLOCK);
                client = c;
                fprintf(stderr, "gfly_shim: client connected\n");
            }
        }

        time_t now = time(NULL);
        if (now != last_check) {
            last_check = now;
            int idx = read_latest_index();
            if (idx >= 0 && idx != cur_idx) {
                char path[128];
                snprintf(path, sizeof(path), "/blackbox/gls_flyctrl/GFLY%03d.DAT", idx);
                int nfd = open(path, O_RDONLY);
                if (nfd >= 0) {
                    if (fd >= 0) close(fd);
                    fd = nfd;
                    cur_idx = idx;
                    len = 0;
                    if (lseek(fd, 0, SEEK_END) > 4096) lseek(fd, -4096, SEEK_END);
                    else lseek(fd, 0, SEEK_SET);
                    fprintf(stderr, "gfly_shim: opened %s\n", path);
                }
            }
        }
        if (fd < 0) { usleep(20000); continue; }

        ssize_t n = read(fd, buf + len, sizeof(buf) - len);
        if (n > 0) {
            len += (size_t)n;
            size_t i = 0;
            while (i + 6 <= len) {
                if (buf[i] != 0x55) { i++; continue; }
                int total = buf[i+1] | ((buf[i+2] & 3) << 8);
                if (total < 6 || i + (size_t)total > len) break;
                const uint8_t *p = buf + i;
                if (crc_hdr(p,3) != p[3] || crc16(p,total-2) != rdu16(p+total-2)) { i++; continue; }
                const uint8_t *body = p + 4;
                int blen = total - 6;
                if (blen >= 6) {
                    uint16_t type = rdu16(body);
                    uint32_t tick = rdu32(body + 2);
                    uint8_t key = (uint8_t)(tick & 0xff);
                    if (type == 0x4A4D && blen >= 6 + 70) {
                        const uint8_t *pay = body + 6;
                        if (blen >= 6 + 88) {
                            uint8_t d[88];
                            for (int k=0;k<88;k++) d[k] = pay[k] ^ key;
                            float gyro[3], acc[3], q[4], temp;
                            for (int k=0;k<3;k++) gyro[k] = rdf32(d + k*4);
                            for (int k=0;k<3;k++) acc[k] = rdf32(d + 12 + k*4);
                            temp = rdf32(d + 36);
                            for (int k=0;k<4;k++) q[k] = rdf32(d + 54 + k*4);
                            double roll,pitch,yaw;
                            euler_deg(q[0],q[1],q[2],q[3],&roll,&pitch,&yaw);
                            int m = snprintf(line, sizeof(line),
                                "Q %u %.3f g %.5f %.5f %.5f a %.5f %.5f %.5f q %.6f %.6f %.6f %.6f e %.3f %.3f %.3f t %.2f\n",
                                tick, (double)tick/3840000.0, gyro[0],gyro[1],gyro[2], acc[0],acc[1],acc[2],
                                q[0],q[1],q[2],q[3], roll,pitch,yaw, temp);
                            if (m > 0) {
                                if (client >= 0) {
                                    ssize_t w = send(client, line, (size_t)m, MSG_NOSIGNAL | MSG_DONTWAIT);
                                    if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                                        close(client); client = -1;
                                    }
                                }
                            }
                        }
                    }
                }
                i += (size_t)total;
            }
            if (i > 0) { memmove(buf, buf + i, len - i); len -= i; }
            if (len == sizeof(buf)) len = 0;
        } else if (n == 0) {
            usleep(5000);
        } else if (errno != EAGAIN && errno != EINTR) {
            perror("read"); break;
        }
    }
    if (client >= 0) close(client);
    if (fd >= 0) close(fd);
    close(srv);
    return 0;
}
