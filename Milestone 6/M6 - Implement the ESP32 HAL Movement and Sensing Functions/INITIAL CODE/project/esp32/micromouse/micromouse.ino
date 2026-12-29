#include <Arduino.h>
#include <stdio.h>
#include <string.h>

#include "mouse_hal.h"
#include "robot_config.h"

#if MM_RADIOS_ENABLED
#include <BluetoothSerial.h>
extern BluetoothSerial SerialBT;
#endif

extern "C" void mm_gyro_test(void);
extern "C" void mm_bluetooth_stop(void);

static char bluetoothInputLine[48];
static size_t bluetoothInputLength = 0;
static bool manualCommandSeen = false;
static bool solverAlreadyStarted = false;

static void consolePrint(const char *message)
{
    Serial.println(message);

#if MM_RADIOS_ENABLED
    if (SerialBT.hasClient()) {
        SerialBT.println(message);
    }
#endif
}

static void printHelp()
{
    consolePrint("");
    consolePrint("T36 ESP32 HAL TEST CONSOLE - Bluetooth Classic");
    consolePrint("Device: T36_WALL_PI");
    consolePrint("SENSE - read left/front/right ToF sensors at the current cell");
    consolePrint("FWD   - move forward one cell (front wall check first)");
    consolePrint("R     - turn right 90 degrees");
    consolePrint("L     - turn left 90 degrees");
    consolePrint("U     - turn around 180 degrees");
    consolePrint("G     - MPU6050 gyro diagnostic");
    consolePrint("RUN   - run M1 solver; Bluetooth turns off before autonomous run");
    consolePrint("HELP  - show this message");
    consolePrint("Send one command at a time, ending with newline.");
    consolePrint("");
}

static void reportMove(const char *name, mm_status_t result)
{
    char message[80];

    const char *status = result == MM_OK ? "MM_OK" :
                         result == MM_BLOCKED ? "MM_BLOCKED" : "MM_FAULT";

    snprintf(message, sizeof(message), "%s -> %s", name, status);
    consolePrint(message);
}

static void executeCommand(char *command)
{
    while (*command == ' ' || *command == '\t') {
        ++command;
    }

    for (char *p = command; *p; ++p) {
        if (*p >= 'a' && *p <= 'z') {
            *p = (char)(*p - ('a' - 'A'));
        }
    }

    if (command[0] == '\0') {
        return;
    }

    if (strcmp(command, "HELP") == 0 || strcmp(command, "H") == 0) {
        printHelp();
        return;
    }

    if (solverAlreadyStarted) {
        consolePrint("Solver already ran. Reset the ESP32 before another command.");
        return;
    }

    if (strcmp(command, "RUN") == 0) {
        if (manualCommandSeen) {
            consolePrint("RUN_REJECTED: reset the ESP32, then send RUN before manual tests.");
            return;
        }

        consolePrint("RUN accepted. Bluetooth will now turn off before the autonomous run.");

#if MM_RADIOS_ENABLED
        SerialBT.flush();
        delay(200);
        mm_bluetooth_stop();
#endif

        solverAlreadyStarted = true;
        solver_run();
        Serial.println("Solver returned. Reset the ESP32 before another run.");
        return;
    }

    if (strcmp(command, "SENSE") == 0) {
        manualCommandSeen = true;

        const uint8_t walls = mm_sense();
        char message[120];

        snprintf(message, sizeof(message),
                 "WALL_BITS: LEFT=%d FRONT=%d RIGHT=%d (1=wall, 0=open)",
                 (walls & MM_SEE_LEFT) ? 1 : 0,
                 (walls & MM_SEE_FRONT) ? 1 : 0,
                 (walls & MM_SEE_RIGHT) ? 1 : 0);
        consolePrint(message);
    } else if (strcmp(command, "FWD") == 0) {
        manualCommandSeen = true;
        reportMove("FWD 1 CELL", mm_forward(1));
    } else if (strcmp(command, "R") == 0 || strcmp(command, "RIGHT") == 0) {
        manualCommandSeen = true;
        reportMove("RIGHT 90", mm_turn(1));
    } else if (strcmp(command, "L") == 0 || strcmp(command, "LEFT") == 0) {
        manualCommandSeen = true;
        reportMove("LEFT 90", mm_turn(-1));
    } else if (strcmp(command, "U") == 0 || strcmp(command, "UTURN") == 0) {
        manualCommandSeen = true;
        reportMove("U-TURN 180", mm_turn(2));
    } else if (strcmp(command, "G") == 0 || strcmp(command, "GYRO") == 0) {
        manualCommandSeen = true;
        mm_gyro_test();
    } else {
        consolePrint("Unknown command. Send HELP.");
    }
}

static void pollBluetoothInput()
{
#if MM_RADIOS_ENABLED
    while (SerialBT.available() > 0) {
        const char c = (char)SerialBT.read();

        if (c == '\r') {
            continue;
        }

        if (c == '\n') {
            bluetoothInputLine[bluetoothInputLength] = '\0';
            executeCommand(bluetoothInputLine);
            bluetoothInputLength = 0;
            bluetoothInputLine[0] = '\0';
        } else if (bluetoothInputLength < sizeof(bluetoothInputLine) - 1) {
            bluetoothInputLine[bluetoothInputLength++] = c;
        } else {
            bluetoothInputLength = 0;
            bluetoothInputLine[0] = '\0';
            consolePrint("Input too long; command discarded.");
        }
    }
#endif
}

void setup()
{
    Serial.begin(115200);
    delay(300);

    Serial.println();
    Serial.println("Starting T36 HAL and Bluetooth command console...");

    mm_begin(TEAM_ID);
    printHelp();
    consolePrint("Connect to T36_WALL_PI and send HELP if the help text was missed.");
}

void loop()
{
    pollBluetoothInput();
    delay(2);
}
