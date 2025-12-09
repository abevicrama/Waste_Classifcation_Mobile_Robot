// ===============================
// IR Beacon Transmitter (4 corners)
// 38 kHz modulated IR signals
// ===============================

const uint8_t LED1 = 5;   // Corner 1
const uint8_t LED2 = 6;   // Corner 2
const uint8_t LED3 = 9;   // Corner 3
const uint8_t LED4 = 10;  // Corner 4

const unsigned long SLOT_MS = 50;      // ON duration for each LED
const unsigned long CYCLE_MS = 200;    // Total cycle = 4 × SLOT (50ms each)

void send38kHz(uint8_t pin, unsigned long ms) {
  unsigned long t0 = micros();
  while ((micros() - t0) < ms * 1000UL) {
    // ~38 kHz = 26 microsecond period (13 high + 13 low)
    digitalWrite(pin, HIGH);
    delayMicroseconds(13);
    digitalWrite(pin, LOW);
    delayMicroseconds(13);
  }
}

void setup() {
  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);
  pinMode(LED3, OUTPUT);
  pinMode(LED4, OUTPUT);

  digitalWrite(LED1, LOW);
  digitalWrite(LED2, LOW);
  digitalWrite(LED3, LOW);
  digitalWrite(LED4, LOW);
}

void loop() {

  // -------- Corner 1 --------
  send38kHz(LED1, SLOT_MS);
  // wait until next slot
  delay(0); // no extra delay needed

  // -------- Corner 2 --------
  send38kHz(LED2, SLOT_MS);

  // -------- Corner 3 --------
  send38kHz(LED3, SLOT_MS);

  // -------- Corner 4 --------
  send38kHz(LED4, SLOT_MS);

  // End of cycle: optional dead-time
  // delay(10);  // uncomment if reflections caused noise
}
