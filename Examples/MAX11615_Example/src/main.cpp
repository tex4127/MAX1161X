/**
 * This examle outlines how to take measurements using the MAX11615 and leverages 
 * digital filters to help accout for stability issues.
 * 
 */

#include <Arduino.h>
#include <Wire.h>
#include <IIR_Filter.h>
#include <MAX1161X.h>

#define SPECFUNC_RECDATA 0x01
#define NUM_AIN 1
#define IIR_ALPHA 0.8f
#define BUFFER_LEN 100

typedef enum{
  RECORDDATA_30 = 10,
} SerialCommands_e;

uint8_t ledBloom = 0;
IIR_Filter_t AIN_Filters[NUM_AIN] = {0};
size_t buffer_ind = 0;
float AIN_Buffers[NUM_AIN][BUFFER_LEN] = {0};

uint8_t SpecFunc = 0x00; 
uint32_t RECDATA_TIMER = 0;
float recDataVal = 0.0f;
float recDataArr[30] = {0};

/* Union used for interface in the API */
union MAX1161X_intf_u{
  struct{
    uint8_t addr;
    TwoWire *m_i2c;
  } i2c;
};

/* Interface instance to use with MAX1161X API */
MAX1161X_intf_u adc_intf = {MAX11615_I2C_ADDR, &Wire};

/* MAX1161X Structure to be configured and used with MAX1161X API */
MAX1161X_Dev_t adc = {0};

int8_t MAX1161X_I2C_Read(uint8_t *buf, uint32_t len, void *intf_ptr);
int8_t MAX1161X_I2C_Write(const uint8_t *buf, uint32_t len, void *intf_ptr);
void MAX1161X_Delay_us(uint32_t period_us);

void HandleSerialData(Stream *ser);
float average(float *buffer, size_t len);

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  for (uint8_t i = 0; i < NUM_AIN; i++){
    IIR_Filter_Init(IIR_ALPHA, &AIN_Filters[i]);
  }
  delay(100);
  Serial.begin(115200);
  while(!Serial)
    ;
  int8_t api_res = MAX1161X_STATUS_OK;
  adc_intf.i2c.m_i2c->begin();
  adc.read = MAX1161X_I2C_Read;
  adc.write = MAX1161X_I2C_Write;
  adc.delay = MAX1161X_Delay_us;
  adc.intf_ptr = &adc_intf;
  api_res = max11615_init(&adc);
  if(api_res){
    Serial.printf("Error initializing MAX11615; Error code %d", api_res);
    while(1){
      delay(300);
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    }
  }
  Serial.printf("MAX11615 Initialized\n");

}

void loop() {
  unsigned long st = millis();
  while(millis() - st < 1000){
    for (uint8_t i = 0 ; i < NUM_AIN; i++){
      max1161x_readADC_differential(MAX1161X_CS_AIN0, &AIN_Buffers[i][buffer_ind], &adc);
    }
    buffer_ind++;
    if(buffer_ind >= BUFFER_LEN){
      for (uint8_t i = 0 ; i < NUM_AIN; i++){
        IIR_Filter_Update(average(AIN_Buffers[i], BUFFER_LEN), &AIN_Filters[i]);
      }
      buffer_ind = 0;
    }
  }
  digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  HandleSerialData(&Serial);
  if(SpecFunc &  SPECFUNC_RECDATA){
    recDataVal = AIN_Filters[0].out;
    RECDATA_TIMER--;
    recDataArr[RECDATA_TIMER] = recDataVal;
    if (RECDATA_TIMER == 0){
      SpecFunc &= 0xFE;
      recDataVal = average(recDataArr, 30);
    }
  }
  Serial.printf("%0.6f,", recDataVal);
  for(uint8_t i = 0; i < NUM_AIN; i++){
    Serial.printf("%0.6f,", AIN_Filters[i].out);
  }
  Serial.printf("%02x\n", SpecFunc);
}

float average(float *buffer, size_t len){
  float sum = 0;
  for (size_t i = 0 ; i < len; i++){
    sum += buffer[i];
  }
  return sum/len;
};

void HandleSerialData(Stream *ser){
  while(ser->available()){
    if(ser->read() != '<') continue;
    char inData[BUFFER_LEN];
    ser->readBytesUntil('>', inData, BUFFER_LEN);
    Serial.printf("InData -> %s\n", inData);
    char *tok = strtok(inData, ",");
    if (NULL == tok) return;
    SerialCommands_e cmd = SerialCommands_e(atoi(tok));
    switch (cmd){
      case (SerialCommands_e::RECORDDATA_30):
      SpecFunc |= 0x01;
      RECDATA_TIMER = 30;
      break;
      default:
      Serial.printf("Error, command not recognized\n");
      break;
    }
  }
}

int8_t MAX1161X_I2C_Write(const uint8_t *buf, uint32_t len, void *intf_ptr){
  int8_t res = MAX1161X_STATUS_OK;
  MAX1161X_intf_u *comm = NULL;
  if (intf_ptr){
    comm = (MAX1161X_intf_u *)intf_ptr;
    comm->i2c.m_i2c->beginTransmission(comm->i2c.addr);
    comm->i2c.m_i2c->write(buf, len);
    if(comm->i2c.m_i2c->endTransmission()) res = MAX1161X_E_COM_FAIL;
    #ifdef __DEBUG__
    Serial.printf("MAX1161X_I2C_Write() -> ");
    for (uint32_t i = 0 ; i < len; i++) Serial.printf("0x%02x ", buf[i]);
    Serial.printf("\n");
    #endif
  } else{
    res = MAX1161X_E_NULL_INTF;
  }
  return res;
}

int8_t MAX1161X_I2C_Read(uint8_t *buf, uint32_t len, void *intf_ptr){
  int8_t res = MAX1161X_STATUS_OK;
  MAX1161X_intf_u *comm = NULL;
  if (intf_ptr){
    comm = (MAX1161X_intf_u *)intf_ptr;
    comm->i2c.m_i2c->requestFrom((int)comm->i2c.addr, 2);
    comm->i2c.m_i2c->readBytes(buf, len);
    #ifdef __DEBUG__
    uint16_t by = (buf[0]<<8) | buf[1];
    Serial.printf("MAX1161X_I2C_Read %04x | %lu | %lu\n", by, by, adc.conversionTime);
    #endif
  } else{
    res = MAX1161X_E_NULL_INTF;
  }
  return res;
}
void MAX1161X_Delay_us(uint32_t period_us){
  delayMicroseconds(period_us);
  //delay(1);
}



