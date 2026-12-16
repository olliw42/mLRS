//*******************************************************
// Copyright (c) MLRS project
// GPL3
// https://www.gnu.org/licenses/gpl-3.0.de.html
//*******************************************************
// Linux run configuration, from the command line
//*******************************************************
#ifndef LINUX_CONFIG_H
#define LINUX_CONFIG_H
#pragma once


#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dirent.h>
#include <unistd.h>
#include <limits.h>


struct tLinuxConfig {
    char spidev[PATH_MAX];
    char gpiochip[PATH_MAX];
    char serial_spec[256];
    char cli_spec[256];
    char eeprom_path[PATH_MAX];
    char board_id[64];   // stable per adapter, used for the uid and the eeprom file
    unsigned rst_line;
    unsigned busy_line;
    unsigned dio_line;
    uint32_t spi_hz;
};

tLinuxConfig linux_config;


static void linux_config_usage(const char* prog)
{
    fprintf(stderr,
        "usage: %s [options]\n"
        "  --spidev PATH     default: the only /dev/dln2/spidev-* , if there is one\n"
        "  --gpiochip PATH   default: derived from the spidev\n"
        "  --rst N           default 20\n"
        "  --busy N          default 21\n"
        "  --dio N           default 22\n"
        "  --hz HZ           SPI clock, default 5681818\n"
        "  --serial SPEC     pty (default), stdio, tcp:PORT, or a tty path\n"
        "  --cli SPEC        cli port, same forms, default pty (tx only)\n"
        "  --eeprom PATH     setup file, default ~/.config/mlrs/<role>-<board>.bin\n",
        prog);
    exit(2);
}


static int linux_config_only_dln2_spidev(char* out, size_t outlen)
{
    DIR* d = opendir("/dev/dln2");
    if (!d) return 0;
    int n = 0;
    struct dirent* e;
    while ((e = readdir(d))) {
        if (strncmp(e->d_name, "spidev-", 7)) continue;
        n++;
        snprintf(out, outlen, "/dev/dln2/%s", e->d_name);
    }
    closedir(d);
    return n;
}


// /dev/dln2/spidev-<serial> -> /dev/dln2/gpiochip-<serial>
static int linux_config_gpiochip_from_spidev(const char* spidev, char* out, size_t outlen)
{
    const char* mark = strstr(spidev, "spidev-");
    if (!mark) return -1;
    snprintf(out, outlen, "%.*sgpiochip-%s", (int)(mark - spidev), spidev, mark + strlen("spidev-"));
    return access(out, F_OK) ? -1 : 0;
}


static void linux_config_board_id(const char* spidev, char* out, size_t outlen)
{
    const char* mark = strstr(spidev, "spidev-");
    if (mark) {
        snprintf(out, outlen, "%s", mark + strlen("spidev-"));
        return;
    }
    snprintf(out, outlen, "%s", spidev);
    for (char* p = out; *p; p++) if (*p == '/') *p = '_';
}


void linux_config_init(int argc, char** argv)
{
    memset(&linux_config, 0, sizeof(linux_config));
    linux_config.rst_line = 20;
    linux_config.busy_line = 21;
    linux_config.dio_line = 22;
    linux_config.spi_hz = 5681818;
    snprintf(linux_config.serial_spec, sizeof(linux_config.serial_spec), "pty");
    snprintf(linux_config.cli_spec, sizeof(linux_config.cli_spec), "pty");

    for (int i = 1; i < argc; i++) {
        const char* a = argv[i];
        const char* v = (i + 1 < argc) ? argv[i + 1] : NULL;
        if (!strcmp(a, "-h") || !strcmp(a, "--help")) linux_config_usage(argv[0]);
        if (!v) linux_config_usage(argv[0]);
        if (!strcmp(a, "--spidev"))   snprintf(linux_config.spidev, sizeof(linux_config.spidev), "%s", v);
        else if (!strcmp(a, "--gpiochip")) snprintf(linux_config.gpiochip, sizeof(linux_config.gpiochip), "%s", v);
        else if (!strcmp(a, "--rst"))    linux_config.rst_line = atoi(v);
        else if (!strcmp(a, "--busy"))   linux_config.busy_line = atoi(v);
        else if (!strcmp(a, "--dio"))    linux_config.dio_line = atoi(v);
        else if (!strcmp(a, "--hz"))     linux_config.spi_hz = atoi(v);
        else if (!strcmp(a, "--serial")) snprintf(linux_config.serial_spec, sizeof(linux_config.serial_spec), "%s", v);
        else if (!strcmp(a, "--cli"))    snprintf(linux_config.cli_spec, sizeof(linux_config.cli_spec), "%s", v);
        else if (!strcmp(a, "--eeprom")) snprintf(linux_config.eeprom_path, sizeof(linux_config.eeprom_path), "%s", v);
        else linux_config_usage(argv[0]);
        i++;
    }

    if (!linux_config.spidev[0]) {
        char found[PATH_MAX];
        int n = linux_config_only_dln2_spidev(found, sizeof(found));
        if (n != 1) {
            fprintf(stderr, "found %d adapters in /dev/dln2, pass --spidev\n", n);
            exit(2);
        }
        snprintf(linux_config.spidev, sizeof(linux_config.spidev), "%s", found);
    }
    if (!linux_config.gpiochip[0] &&
        linux_config_gpiochip_from_spidev(linux_config.spidev, linux_config.gpiochip, sizeof(linux_config.gpiochip)) < 0) {
        fprintf(stderr, "no gpiochip for %s, pass --gpiochip\n", linux_config.spidev);
        exit(2);
    }

    linux_config_board_id(linux_config.spidev, linux_config.board_id, sizeof(linux_config.board_id));

    if (!linux_config.eeprom_path[0]) {
        const char* home = getenv("HOME");
        if (!home) home = "/tmp";
#if defined TX_LINUX_SX1262
        const char* role = "tx";
#elif defined RX_LINUX_SX1262
        const char* role = "rx";
#else
  #error Linux target is neither TX_LINUX_SX1262 nor RX_LINUX_SX1262
#endif
        snprintf(linux_config.eeprom_path, sizeof(linux_config.eeprom_path),
                 "%s/.config/mlrs/%s-%s.bin", home, role, linux_config.board_id);
    }

    fprintf(stderr, "radio  %s\n", linux_config.spidev);
    fprintf(stderr, "gpio   %s  rst %u busy %u dio %u\n",
            linux_config.gpiochip, linux_config.rst_line, linux_config.busy_line, linux_config.dio_line);
    fprintf(stderr, "eeprom %s\n", linux_config.eeprom_path);
}


#endif // LINUX_CONFIG_H
