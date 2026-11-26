#include "GCodeParser.h"

#ifdef ARDUINO
File file;

void listDir(fs::FS &fs, const char *dirname, uint8_t levels) {
  Serial.printf("[SD] Listing: %s\n", dirname);
  File root = fs.open(dirname);
  if (!root || !root.isDirectory()) {
    Serial.println("[SD] Failed.");
    return;
  }
  File f = root.openNextFile();
  while (f) {
    if (f.isDirectory()) {
      Serial.print("  DIR : ");
      Serial.println(f.name());
      if (levels)
        listDir(fs, f.name(), levels - 1);
    } else {
      Serial.print("  FILE: ");
      Serial.print(f.name());
      Serial.print("  SIZE: ");
      Serial.println(f.size());
    }
    f = root.openNextFile();
  }
}

void writeFile(fs::FS &fs, const char *path, const char *message) {
  File f = fs.open(path, FILE_WRITE);
  if (!f) {
    Serial.println("[SD] Write open failed.");
    return;
  }
  f.print(message) ? Serial.println("[SD] Written.")
                   : Serial.println("[SD] Write failed.");
  f.close();
}

void appendFile(fs::FS &fs, const char *path, const char *message) {
  File f = fs.open(path, FILE_APPEND);
  if (!f) {
    Serial.println("[SD] Append open failed.");
    return;
  }
  f.print(message) ? Serial.println("[SD] Appended ✅")
                   : Serial.println("[SD] Append failed.");
  f.close();
}

void readFile(fs::FS &fs, const char *path) {
  Serial.printf("[SD] Reading file: %s\n", path);
  File f = fs.open(path);
  if (!f) {
    Serial.println("[SD] Failed to open file for reading");
    return;
  }
  while (f.available()) {
    Serial.write(f.read());
  }
  Serial.println();
  f.close();
}

int countLinesInFile(fs::FS &fs, const char *path) {
  File tempFile = fs.open(path);
  if (!tempFile) {
    Serial.println("[SD] Line count open failed.");
    return -1;
  }
  int lineCount = 0;
  while (tempFile.available()) {
    if (tempFile.read() == '\n')
      lineCount++;
  }
  if (tempFile.size() > 0 && tempFile.peek() != '\n')
    lineCount++;
  tempFile.close();
  Serial.printf("[SD] Lines in %s: %d\n", path, lineCount);
  return lineCount;
}
#endif

int totalLines = 0;
int myconut = 0;

String readNextLine() {
#ifdef ARDUINO
  if (file && file.available())
    return file.readStringUntil('\n');
#endif
  return "";
}

bool parseCartesianLine(String line, float &x, float &y, float &z, float &e) {
  line.trim();
  if (line.length() == 0)
    return false;

  line.replace(",", " ");
  line.replace(";", " ");

  float val1, val2, val3, val4, val5;
  int parsedCount =
      sscanf(line.c_str(), "%f %f %f %f %f", &val1, &val2, &val3, &val4, &val5);

  if (parsedCount == 5) {
    x = val1;
    y = val2;
    z = val3;
    e = val5;
    return true;
  } else if (parsedCount == 4) {
    x = val1;
    y = val2;
    z = val3;
    e = val4;
    return true;
  }
  return false;
}
