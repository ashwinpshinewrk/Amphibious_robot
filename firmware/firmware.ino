#include <QuickPID.h>

#include <FatFSUSB.h>

#include <micro_ros_arduino.h>

#define LED_PIN 25
#define BUZZER_PIN 0

void ledToggle(bool &isOn){
  if (isOn) {
    digitalWriteFast(LED_PIN, LOW);
    isOn = false;
  }else{
    digitalWriteFast(LED_PIN, HIGH);
    isOn = true;
  }
}

void ledTask(void *pvParameters){
  const TickType_t xDelay500ms {pdMS_TO_TICKS(250)};
  bool isOn {false};

  for(;;) {
    ledToggle(isOn);
    vTaskDelay(xDelay500ms);
  }
}

void BuzzerToggle(bool &isOn){
  isOn = !isOn;
  if (isOn) {
    tone(BUZZER_PIN,2000);
  }else{
    noTone(BUZZER_PIN); 
  }
}

void BuzzerTask(void *pvParameters){
  const TickType_t xDelay500ms {pdMS_TO_TICKS(1000)};
  bool isOn {false};
  for(;;) {
    BuzzerToggle(isOn);
    vTaskDelay(xDelay500ms);
  }
}

void setup(){
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUZZER_PIN,OUTPUT);
  xTaskCreate(ledTask, "LED Task", 256, NULL, 1, NULL);
  xTaskCreate(BuzzerTask, "Buzzer Task", 256, NULL, 1, NULL);
}

void loop(){
  vTaskDelay(portMAX_DELAY);
}