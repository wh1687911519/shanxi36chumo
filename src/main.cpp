#include <Arduino.h>

#define DATA1 5
#define LATCH1 6
#define CLOCK1 7
#define DATA2 2
#define LATCH2 3
#define CLOCK2 4

// 36个触摸引脚
const int touchPins[36] = {
  22, 23, 24, 25, 26, 27, 28, 29, 30, 31,
  32, 33, 34, 35, 36, 37, 38, 39, 40, 41,
  42, 43, 44, 45, 46, 47, 48, 49, 50, 51,
  52, 53, A0, A1, A2, A3
};

const int NUM_TOUCH = 36;

uint32_t reg1 = 0;
uint32_t reg2 = 0;

int nowPlaying = 0;

bool lastTouch[36] = {false};
bool touchPress[36] = {false};
unsigned long touchTime[36] = {0};

const int debounce = 50;
const int cmdDelay = 30;
const unsigned long touchStartupIgnore = 500;

unsigned long cmdDelayTime = 0;
unsigned long touchStartupTime = 0;
bool cmdPending = false;
int pendingChannel = 0;
bool isTouchTriggered = false;
bool isStopCommand = false;
bool touchScanReady = false;

void write595(uint8_t dp, uint8_t cp, uint8_t lp, uint32_t d);
void setOut(int g, int n, bool s);
void sendMsg(int n);
void startPlay(int touch, bool fromTouch);
void processSerial();
void handleCommand(const char *s);
void checkTouch();
void stopAll();

void setup() {
  Serial.begin(9600);

  Serial.println("系统启动");

  pinMode(DATA1, OUTPUT);
  pinMode(LATCH1, OUTPUT);
  pinMode(CLOCK1, OUTPUT);

  pinMode(DATA2, OUTPUT);
  pinMode(LATCH2, OUTPUT);
  pinMode(CLOCK2, OUTPUT);

  for (int i = 0; i < NUM_TOUCH; i++) {
    pinMode(touchPins[i], INPUT_PULLUP);

    // Use each input's startup level as its initial state to avoid a false press.
    bool pressed = (digitalRead(touchPins[i]) == LOW);
    lastTouch[i] = pressed;
    touchPress[i] = pressed;
    touchTime[i] = millis();
  }

  touchStartupTime = millis();

  write595(DATA1, CLOCK1, LATCH1, 0);
  write595(DATA2, CLOCK2, LATCH2, 0);
}

void loop() {
  processSerial();
  checkTouch();

  // 处理指令延时
  if (cmdPending && (millis() - cmdDelayTime >= cmdDelay)) {
    cmdPending = false;

    if (isStopCommand) {
      stopAll();
      isStopCommand = false;
    } else if (pendingChannel > 0) {
      if (nowPlaying != pendingChannel) {
        stopAll();
      }

      if (pendingChannel <= 18) {
        setOut(1, pendingChannel, HIGH);
      } else if (pendingChannel <= 36) {
        setOut(2, pendingChannel - 18, HIGH);
      }

      nowPlaying = pendingChannel;

      if (isTouchTriggered) {
        sendMsg(pendingChannel);
      }
    }
  }
}


void write595(uint8_t dp, uint8_t cp, uint8_t lp, uint32_t d) {
  digitalWrite(lp, LOW);

  for (int i = 2; i >= 0; i--) {
    uint8_t b = (d >> (i * 8)) & 0xFF;
    shiftOut(dp, cp, MSBFIRST, b);
  }

  digitalWrite(lp, HIGH);
}

void setOut(int g, int n, bool s) {
  if (n < 1 || n > 18) return;

  int b = n - 1;

  switch (g) {
    case 1:
      if (s) {
        reg1 = reg1 | (1UL << b);
      } else {
        reg1 = reg1 & ~(1UL << b);
      }
      write595(DATA1, CLOCK1, LATCH1, reg1);
      break;

    case 2:
      if (s) {
        reg2 = reg2 | (1UL << b);
      } else {
        reg2 = reg2 & ~(1UL << b);
      }
      write595(DATA2, CLOCK2, LATCH2, reg2);
      break;
  }
}

void sendMsg(int n) {
  Serial.print("T");
  Serial.println(n);
}

void stopAll() {
  if (nowPlaying > 0) {
    if (nowPlaying <= 18) {
      setOut(1, nowPlaying, LOW);
    } else if (nowPlaying <= 36) {
      setOut(2, nowPlaying - 18, LOW);
    }
  }

  nowPlaying = 0;
  reg1 = 0;
  reg2 = 0;

  write595(DATA1, CLOCK1, LATCH1, 0);
  write595(DATA2, CLOCK2, LATCH2, 0);
}

void startPlay(int touch, bool fromTouch) {
  if (touch < 1 || touch > NUM_TOUCH) return;

  cmdPending = true;
  pendingChannel = touch;
  cmdDelayTime = millis();
  isTouchTriggered = fromTouch;
  isStopCommand = false;

  if (nowPlaying != 0 && nowPlaying != touch) {
    stopAll();
  }
}

void processSerial() {
  static char rxBuf[16];
  static uint8_t rxIndex = 0;

  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      rxBuf[rxIndex] = '\0';

      if (rxIndex > 0) {
        handleCommand(rxBuf);
      }

      rxIndex = 0;
    } else {
      if (rxIndex < sizeof(rxBuf) - 1) {
        rxBuf[rxIndex++] = c;
      } else {
        rxIndex = 0;
      }
    }
  }
}

void handleCommand(const char *s) {
  if (s[0] == 'P') {
    int n = atoi(s + 1);

    if (n >= 1 && n <= NUM_TOUCH) {
      startPlay(n, false);
    }

  } else if (strcmp(s, "STOP") == 0) {
    cmdPending = true;
    cmdDelayTime = millis();
    isStopCommand = true;
    isTouchTriggered = false;
    pendingChannel = 0;
  }
}

void checkTouch() {
  unsigned long now = millis();

  // Ignore touch transitions during startup while synchronizing input states.
  if (!touchScanReady && now - touchStartupTime < touchStartupIgnore) {
    for (int i = 0; i < NUM_TOUCH; i++) {
      bool pressed = (digitalRead(touchPins[i]) == LOW);
      lastTouch[i] = pressed;
      touchPress[i] = pressed;
      touchTime[i] = now;
    }
    return;
  }

  touchScanReady = true;

  for (int i = 0; i < NUM_TOUCH; i++) {
    int touchIndex = i + 1;
    bool r = (digitalRead(touchPins[i]) == LOW);

    if (r != lastTouch[i]) {
      touchTime[i] = now;
    }

    if (now - touchTime[i] > debounce) {
      if (r != touchPress[i]) {
        touchPress[i] = r;

        if (touchPress[i]) {
          startPlay(touchIndex, true);
        }
      }
    }

    lastTouch[i] = r;
  }
}
