// CPE 301 Final Project - Water Cooling System
// Bella Desai and Gabriel Zamarripa
#include <Arduino.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <stdio.h>
#include <string.h>

// Calibration and timing
const int TEMP_ON = 300;      // tenths of a degree C
const int TEMP_OFF = 280;
const int TEMP_MAX = 450;
const uint16_t WATER_MIN = 100;
const uint32_t FLOW_TIMEOUT = 5000;
const uint32_t DISPLAY_INTERVAL = 60000;
const uint32_t DHT_INTERVAL = 2000;
const uint32_t ADC_STUCK_INTERVAL = 600000; // exact same ADC value for 10 min
const bool SET_RTC_FROM_BUILD = false;

enum State { OFF, IDLE, ACTIVE, ERROR };
State state = OFF;
void changeState(State next, const char *reason);
const char *fault = "";
volatile bool startRequest = false;
volatile uint32_t flowPulses = 0;
uint32_t lastDisplay = 0, lastWater = 0, lastDht = 0;
uint32_t dhtStart = 0, lastFlow = 0, flowSample = 0;
uint32_t waterChanged = 0;
bool flowShown = false;
uint32_t previousPulses = 0, pulseSeen = 0, totalPulses = 0;
uint32_t flowRate = 0;
uint16_t water = 0;
int temperature = 0, humidity = 0;
bool waterValid = false, tempValid = false, dhtBusy = false;

ISR(INT4_vect) { startRequest = true; }
ISR(INT3_vect) { ++flowPulses; }

void waitUs(uint32_t us) {
  uint32_t t = micros();
  while ((uint32_t)(micros() - t) < us) {}
}

// UART0: 9600 baud, 8N1
void uartInit() {
  UCSR0B = 0;
  UCSR0A = 0;
  UBRR0H = 0;
  UBRR0L = 103;
  UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
  UCSR0B = _BV(TXEN0);
}

void uartText(const char *s) {
  while (*s) {
    while (!(UCSR0A & _BV(UDRE0))) {}
    UDR0 = *s++;
  }
}

// DS1307: register-level I2C/TWI
void twiInit() {
  TWSR = 0;
  TWBR = 72;
  TWCR = _BV(TWEN);
}

bool twiWait() {
  uint32_t t = millis();
  while (!(TWCR & _BV(TWINT))) {
    if (millis() - t >= 10) return false;
  }
  return true;
}

bool twiStart() {
  TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);
  if (!twiWait()) return false;
  uint8_t s = TWSR & 0xF8;
  return s == 0x08 || s == 0x10;
}

bool twiWrite(uint8_t data, uint8_t expected) {
  TWDR = data;
  TWCR = _BV(TWINT) | _BV(TWEN);
  return twiWait() && (TWSR & 0xF8) == expected;
}

bool twiRead(uint8_t &data, bool ack) {
  TWCR = _BV(TWINT) | _BV(TWEN) | (ack ? _BV(TWEA) : 0);
  if (!twiWait() || (TWSR & 0xF8) != (ack ? 0x50 : 0x58))
    return false;
  data = TWDR;
  return true;
}

void twiStop() {
  TWCR = _BV(TWINT) | _BV(TWEN) | _BV(TWSTO);
  uint32_t t = millis();
  while (TWCR & _BV(TWSTO)) {
    if (millis() - t >= 10) {
      TWCR = 0;
      TWCR = _BV(TWEN);
      break;
    }
  }
}

uint8_t fromBCD(uint8_t v) { return (v >> 4) * 10 + (v & 15); }
uint8_t toBCD(uint8_t v) { return ((v / 10) << 4) | (v % 10); }

bool rtcRead(uint8_t &h, uint8_t &m, uint8_t &s) {
  uint8_t a = 0, b = 0, c = 0;
  bool ok = twiStart() && twiWrite(0xD0, 0x18) &&
            twiWrite(0, 0x28) && twiStart() &&
            twiWrite(0xD1, 0x40) && twiRead(a, true) &&
            twiRead(b, true) && twiRead(c, false);
  twiStop();
  if (!ok || (a & 0x80)) return false;
  s = fromBCD(a & 0x7F);
  m = fromBCD(b & 0x7F);
  if (c & 0x40) {
    uint8_t hour12 = fromBCD(c & 0x1F);
    if (hour12 < 1 || hour12 > 12) return false;
    h = (hour12 % 12) + ((c & 0x20) ? 12 : 0);
  } else h = fromBCD(c & 0x3F);
  return s < 60 && m < 60 && h < 24;
}

void rtcSetBuildTime() {
  const char *t = __TIME__;
  const char *d = __DATE__;
  const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
  uint8_t month = 1;
  for (uint8_t i = 0; i < 12; ++i)
    if (strncmp(d, months + 3 * i, 3) == 0) month = i + 1;
  uint8_t day = (d[4] == ' ' ? 0 : d[4] - '0') * 10 + d[5] - '0';
  uint8_t year = (d[9] - '0') * 10 + d[10] - '0';
  uint8_t sec = (t[6] - '0') * 10 + t[7] - '0';
  uint8_t min = (t[3] - '0') * 10 + t[4] - '0';
  uint8_t hour = (t[0] - '0') * 10 + t[1] - '0';
  const uint8_t offsets[] = {0,3,2,5,0,3,5,1,4,6,2,4};
  int y = 2000 + year - (month < 3);
  uint8_t weekday = (y + y/4 - y/100 + y/400 + offsets[month-1] + day) % 7 + 1;
  uint8_t data[] = {toBCD(sec), toBCD(min), toBCD(hour), weekday,
                    toBCD(day), toBCD(month), toBCD(year), 0};
  bool ok = twiStart() && twiWrite(0xD0, 0x18) && twiWrite(0, 0x28);
  for (uint8_t i = 0; i < sizeof(data) && ok; ++i)
    ok = twiWrite(data[i], 0x28);
  twiStop();
  if (!ok) uartText("RTC set failed\r\n");
}

void logEvent(const char *message) {
  uint8_t h, m, s;
  char buf[24];
  if (rtcRead(h, m, s)) {
    snprintf(buf, sizeof(buf), "[%02u:%02u:%02u] ", h, m, s);
    uartText(buf);
  } else uartText("[RTC unavailable] ");
  uartText(message);
  uartText("\r\n");
}

// LCD1602: RS=7, EN=8, D4-D7=9,10,11,12
void lcdNibble(uint8_t n) {
  if (n & 1) PORTH |= _BV(PH6); else PORTH &= ~_BV(PH6);
  PORTB = (PORTB & ~(_BV(PB4) | _BV(PB5) | _BV(PB6))) |
          ((n & 0x0E) << 3);
  waitUs(2);
  PORTH |= _BV(PH5);
  waitUs(2);
  PORTH &= ~_BV(PH5);
  waitUs(50);
}

void lcdByte(uint8_t value, bool data) {
  if (data) PORTH |= _BV(PH4); else PORTH &= ~_BV(PH4);
  lcdNibble(value >> 4);
  lcdNibble(value & 15);
  if (!data && (value == 1 || value == 2)) waitUs(2000);
}

void lcdInit() {
  DDRH |= _BV(PH4) | _BV(PH5) | _BV(PH6);
  DDRB |= _BV(PB4) | _BV(PB5) | _BV(PB6);
  PORTH &= ~(_BV(PH4) | _BV(PH5) | _BV(PH6));
  waitUs(50000);
  lcdNibble(3); waitUs(5000);
  lcdNibble(3); waitUs(200);
  lcdNibble(3); lcdNibble(2);
  lcdByte(0x28, false);
  lcdByte(0x08, false);
  lcdByte(0x01, false);
  lcdByte(0x06, false);
  lcdByte(0x0C, false);
}

void lcdLine(uint8_t row, const char *s) {
  lcdByte(row ? 0xC0 : 0x80, false);
  for (uint8_t i = 0; i < 16; ++i) {
    if (*s) lcdByte(*s++, true); else lcdByte(' ', true);
  }
}

// ADC0 water level
void adcInit() {
  DDRF &= ~_BV(PF0);
  PORTF &= ~_BV(PF0);
  ADMUX = _BV(REFS0);
  ADCSRB = 0;
  DIDR0 |= _BV(ADC0D);
  ADCSRA = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
}

uint16_t adcRead() {
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC)) {}
  return ADC;
}

// DHT11 single-wire protocol on PA0
void dhtRelease() {
  DDRA &= ~_BV(PA0);
  PORTA |= _BV(PA0);
  dhtBusy = false;
}

bool waitDhtLevel(bool high, uint32_t timeout) {
  uint32_t t = micros();
  while (bool(PINA & _BV(PA0)) != high) {
    if (micros() - t >= timeout) return false;
  }
  return true;
}

bool dhtReadFrame() {
  uint8_t bytes[5] = {0};
  if (!waitDhtLevel(true, 100) || !waitDhtLevel(false, 150) ||
      !waitDhtLevel(true, 150) || !waitDhtLevel(false, 150)) return false;
  for (uint8_t i = 0; i < 40; ++i) {
    if (!waitDhtLevel(true, 120)) return false;
    uint32_t start = micros();
    if (!waitDhtLevel(false, 120)) return false;
    bytes[i / 8] = (bytes[i / 8] << 1) | (micros() - start > 48);
  }
  if ((uint8_t)(bytes[0] + bytes[1] + bytes[2] + bytes[3]) != bytes[4])
    return false;
  if (bytes[0] > 100 || bytes[2] > 50 || bytes[1] > 9 || bytes[3] > 9)
    return false;
  humidity = bytes[0] * 10 + bytes[1];
  temperature = bytes[2] * 10 + bytes[3];
  return humidity <= 1000 && temperature <= 500;
}

const char *stateName() {
  switch (state) {
    case OFF: return "OFF";
    case IDLE: return "IDLE";
    case ACTIVE: return "ACTIVE";
    default: return "ERROR";
  }
}

void tempText(char *buf, size_t size) {
  if (tempValid) snprintf(buf, size, "%d.%d", temperature / 10, temperature % 10);
  else snprintf(buf, size, "--");
}

void showDisplay() {
  char top[32], bottom[32], temp[8], level[8];
  tempText(temp, sizeof(temp));
  if (waterValid) snprintf(level, sizeof(level), "%u", water);
  else snprintf(level, sizeof(level), "--");
  if (state == OFF) {
    lcdLine(0, "System OFF"); lcdLine(1, "Press ON");
  } else if (state == ERROR) {
    snprintf(top, sizeof(top), "ERROR:%s", fault);
    snprintf(bottom, sizeof(bottom), "T:%s W:%s", temp, level);
    lcdLine(0, top); lcdLine(1, bottom);
  } else {
    snprintf(top, sizeof(top), "%s T:%sC", stateName(), temp);
    snprintf(bottom, sizeof(bottom), "W:%s F:%lu/s", level, (unsigned long)flowRate);
    lcdLine(0, top); lcdLine(1, bottom);
  }
  lastDisplay = millis();
}

void logReadings() {
  char buf[112], temp[8], level[8];
  tempText(temp, sizeof(temp));
  if (waterValid) snprintf(level, sizeof(level), "%u", water);
  else snprintf(level, sizeof(level), "--");
  snprintf(buf, sizeof(buf), "%s | T=%s C | Water ADC=%s | Flow=%lu pulses/s | Total=%lu pulses",
           stateName(), temp, level, (unsigned long)flowRate, (unsigned long)totalPulses);
  logEvent(buf);
}

uint32_t snapshotPulses() {
  uint32_t count;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { count = flowPulses; }
  return count;
}

void clearReadings() {
  dhtRelease();
  tempValid = waterValid = false;
  temperature = humidity = 0;
  water = 0;
  flowRate = totalPulses = 0;
  lastWater = millis() - 100;
  lastDht = millis();
}

void changeState(State next, const char *reason) {
  State old = state;
  // De-energize first, before logging or updating the LCD.
  if (next != ACTIVE) PORTA &= ~_BV(PA2);
  EIMSK &= ~(_BV(INT4) | _BV(INT3));
  startRequest = false;
  if (old == ACTIVE) totalPulses += snapshotPulses() - previousPulses;
  if (next == OFF) clearReadings();
  state = next;
  fault = next == ERROR ? reason : "";
  PORTC = (PORTC & 0x0F) | (0x80 >> next);
  flowRate = 0;
  if (next == OFF) {
    EIFR = _BV(INTF4);
    EIMSK |= _BV(INT4);
  } else if (next == ACTIVE) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { flowPulses = 0; }
    previousPulses = pulseSeen = 0;
    flowShown = false;
    flowSample = lastFlow = millis();
    EIFR = _BV(INTF3);
    EIMSK |= _BV(INT3);
    PORTA |= _BV(PA2);
  }
  char buf[70];
  snprintf(buf, sizeof(buf), "%s -> %s (%s)",
           old == OFF ? "OFF" : old == IDLE ? "IDLE" : old == ACTIVE ? "ACTIVE" : "ERROR",
           stateName(), reason);
  logEvent(buf);
  if (old == ACTIVE && next != ACTIVE) logEvent("Pump OFF");
  if (next == ACTIVE && old != ACTIVE) logEvent("Pump ON");
  if (next == ERROR) logReadings();
  showDisplay();
}

void resetToIdle(const char *reason) {
  if (state == ACTIVE) {
    PORTA &= ~_BV(PA2);
    EIMSK &= ~_BV(INT3);
  }
  clearReadings();
  previousPulses = snapshotPulses();
  changeState(IDLE, reason);
}

// Debounced OFF and RESET buttons (active LOW)
struct Button {
  bool raw, stable;
  uint32_t changed;
  Button() : raw(false), stable(false), changed(0) {}
  bool pressed(bool value, uint32_t now) {
    if (value != raw) { raw = value; changed = now; }
    if (raw != stable && now - changed >= 25) {
      stable = raw;
      return stable;
    }
    return false;
  }
};
Button stopButton, resetButton;
bool checkingStart = false;
uint32_t startTime = 0;

void checkButtons(uint32_t now) {
  bool stopHeld = !(PINE & _BV(PE5));
  bool stop = stopButton.pressed(stopHeld, now);
  bool reset = resetButton.pressed(!(PING & _BV(PG5)), now);
  if (state != OFF && stop) {
    checkingStart = false;
    changeState(OFF, "OFF button");
    return;
  }
  if (state == OFF) {
    if (startRequest && !checkingStart) {
      startRequest = false;
      checkingStart = true;
      startTime = now;
    }
    if (checkingStart && now - startTime >= 25) {
      checkingStart = false;
      startRequest = false;
      if (!(PINE & _BV(PE4)) && !stopHeld) resetToIdle("ON button");
    }
  } else {
    checkingStart = false;
    if (reset && !stopHeld) resetToIdle("RESET button");
  }
}

void checkSensors(uint32_t now) {
  if (state == OFF) return;
  if (now - lastWater >= 100) {
    lastWater = now;
    uint16_t reading = adcRead();
    if (!waterValid || reading != water) waterChanged = now;
    water = reading;
    waterValid = true;
    if (state != ERROR && (water < WATER_MIN || water == 1023)) {
      changeState(ERROR, water == 1023 ? "ADC FAULT" : "LOW WATER");
      return;
    }
    if (state != ERROR && now - waterChanged >= ADC_STUCK_INTERVAL) {
      changeState(ERROR, "ADC STUCK");
      return;
    }
  }
  if (!dhtBusy && now - lastDht >= DHT_INTERVAL) {
    lastDht = now;
    PORTA &= ~_BV(PA0);
    DDRA |= _BV(PA0);
    dhtBusy = true;
    dhtStart = now;
  }
  if (dhtBusy && now - dhtStart >= 20) {
    dhtRelease();
    bool hadTemp = tempValid;
    tempValid = dhtReadFrame();
    if (!tempValid && state != ERROR) {
      changeState(ERROR, "DHT FAULT");
      return;
    }
    if (state != ERROR && tempValid) {
      if (temperature >= TEMP_MAX) changeState(ERROR, "OVERHEAT");
      else if (state == IDLE && temperature >= TEMP_ON && waterValid)
        changeState(ACTIVE, "Temperature high");
      else if (state == ACTIVE && temperature <= TEMP_OFF)
        changeState(IDLE, "Temperature safe");
    }
    if (!hadTemp && tempValid) {
      showDisplay();
      logReadings();
    }
  }
}

void checkFlow(uint32_t now) {
  if (state != ACTIVE) return;
  uint32_t count = snapshotPulses();
  if (count != pulseSeen) {
    lastFlow = now;
    pulseSeen = count;
  }
  uint32_t elapsed = now - flowSample;
  if (elapsed >= 1000) {
    uint32_t delta = count - previousPulses;
    flowRate = (delta * 1000UL + elapsed / 2) / elapsed;
    totalPulses += delta;
    previousPulses = count;
    flowSample = now;
    if (delta && !flowShown && !dhtBusy) {
      flowShown = true;
      logEvent("Flow detected");
      showDisplay();
      logReadings();
    }
  }
  if (now - lastFlow >= FLOW_TIMEOUT) changeState(ERROR, "NO FLOW");
}

void setup() {
  PORTA &= ~_BV(PA2);
  DDRA |= _BV(PA2);
  dhtRelease();
  DDRC |= 0xF0;
  PORTC = (PORTC & 0x0F) | 0x80;
  DDRE &= ~(_BV(PE4) | _BV(PE5));
  PORTE |= _BV(PE4) | _BV(PE5);
  DDRG &= ~_BV(PG5);
  PORTG |= _BV(PG5);
  DDRD &= ~(_BV(PD3) | _BV(PD0) | _BV(PD1));
  PORTD |= _BV(PD3) | _BV(PD0) | _BV(PD1);
  EIMSK &= ~(_BV(INT4) | _BV(INT3));
  EICRB = (EICRB & ~(_BV(ISC40) | _BV(ISC41))) | _BV(ISC41);
  EICRA |= _BV(ISC30) | _BV(ISC31);
  uartInit();
  twiInit();
  adcInit();
  lcdInit();
  if (SET_RTC_FROM_BUILD) rtcSetBuildTime();
  changeState(OFF, "System boot");
}

void loop() {
  checkButtons(millis());
  checkSensors(millis());
  checkFlow(millis());
  if (state != OFF && !dhtBusy && millis() - lastDisplay >= DISPLAY_INTERVAL) {
    showDisplay();
    logReadings();
  }
}
