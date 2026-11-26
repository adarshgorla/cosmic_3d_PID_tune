#ifndef GCODE_PARSER_H
#define GCODE_PARSER_H

#include "Config.h"

#ifdef ARDUINO
#include "FS.h"
#include "SD.h"
extern File file;

// SD Card and File Utilities
void listDir(fs::FS &fs, const char *dirname, uint8_t levels = 0);
void writeFile(fs::FS &fs, const char *path, const char *message);
void appendFile(fs::FS &fs, const char *path, const char *message);
void readFile(fs::FS &fs, const char *path);
int countLinesInFile(fs::FS &fs, const char *path);
#endif

extern int totalLines;
extern int myconut;

// SD File utilities & G-code line reader
String readNextLine();

// G-code / Cartesian target parsing
bool parseCartesianLine(String line, float &x, float &y, float &z, float &e);

#endif // GCODE_PARSER_H
