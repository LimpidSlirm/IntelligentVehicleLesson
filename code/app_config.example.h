/* Template for code/app_config.h.
 *
 * build_headless.bat and flash.bat copy this file to code/app_config.h when
 * that file does not exist yet. code/app_config.h is NOT tracked, so every
 * machine keeps its own copy and git pull never overwrites it.
 *
 * Edit code/app_config.h, not this template, when you only need local values.
 * Keep this template's defaults neutral: they are what a fresh clone gets.
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* WiFi network joined by the WiFi SPI module. */
#define APP_WIFI_SSID           ("Mi9 Pro 5G")
#define APP_WIFI_PASSWORD       ("20070510")

/* IPv4 address of the PC that runs the SeekFree assistant TCP server.
 * This is the computer's address, not the board's. Find it with `ipconfig`
 * and pick the adapter on the same subnet the board joins. */
#define APP_TARGET_IP           ("192.168.100.8")

/* TCP port the assistant listens on, and the local port used by the module. */
#define APP_TARGET_PORT         ("9086")
#define APP_LOCAL_PORT          ("6666")

#endif