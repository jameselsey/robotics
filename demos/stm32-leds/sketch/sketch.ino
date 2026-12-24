constexpr int LED_A = 4; // D4 (STM32 PB6), active high.
constexpr int LED_B = 5; // D5 (STM32 PB5), active high.

// Set each LED independently: true lights it, false leaves it off.
constexpr bool LED_A_ON = false;
constexpr bool LED_B_ON = true;

void setup() {
  pinMode(LED_A, OUTPUT);
  pinMode(LED_B, OUTPUT);

  digitalWrite(LED_A, LED_A_ON ? HIGH : LOW);
  digitalWrite(LED_B, LED_B_ON ? HIGH : LOW);
}

void loop() {}
