#include "eeprom_gains.h"

// EEPROM
void saveGains() {
  EEPROM.update(EE_MAGIC0, 'L'); EEPROM.update(EE_MAGIC1, 'F');
  EEPROM.put(EE_DATA, g);
}
void loadGains() {
  if (EEPROM.read(EE_MAGIC0) == 'L' && EEPROM.read(EE_MAGIC1) == 'F') {
    EEPROM.get(EE_DATA, g);
    Serial.println(F("Gains loaded from EEPROM."));
  } else {
    Serial.println(F("No saved gains. Using defaults."));
  }
}
