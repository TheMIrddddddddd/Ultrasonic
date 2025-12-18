#include "stc15f2k60s2.h"

void I2CStart(void);
void I2CStop(void);
void I2CSendByte(unsigned char byt);
unsigned char I2CReceiveByte(void);
unsigned char I2CWaitAck(void);
void I2CSendAck(unsigned char ackbit);


unsigned char PCF8591_ADC(unsigned char channel_num);

void PCF8591_DAC(unsigned char trans_dat);

void EEPROM_Write(unsigned char *EEPROM_String,unsigned char addr,unsigned char num);

void EEPROM_Read(unsigned char *EEPROM_String,unsigned char addr,unsigned char num);