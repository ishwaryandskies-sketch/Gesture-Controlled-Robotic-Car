// Hand gesture controlled car, the hand: an MPU6050 strapped to the back of
// your hand and an nRF24L01 radio, sending how the hand is tilted to the Uno
// on the car.
//
//   MPU6050   SDA A4, SCL A5, VCC 5V, GND
//   radio     CE on 7, CSN on 8, SCK 13, MOSI 11, MISO 12, VCC on 3.3V
//
// The tilt comes from the accelerometer alone: with the hand still, the only
// acceleration it feels is gravity, and the angle of gravity in the board's
// axes is the tilt.
//
//   pitch = atan2(-ax, sqrt(ay^2 + az^2))   positive with the fingers down
//   roll  = atan2(ay, az)                   positive tipped to the right
//
// About twenty times a second this board sends the two angles, in whole
// degrees, as one 4-byte packet. The car's radio answers every packet in
// hardware, so radio.write() says whether it got there, and once a second
// the serial monitor shows the tilt and how many packets were lost.
//
// The car decides what a tilt means (gesturerx). Both radios must agree on
// the channel, the data rate, the address and the payload size.

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

Adafruit_MPU6050 mpu;
RF24 radio(7, 8);  // CE on 7, CSN on 8
const byte address[6] = "CAR01";

// What goes over the air. The car declares the same struct.
struct Packet {
  int16_t pitch;
  int16_t roll;
};

const float DEGREES = 180.0 / M_PI;

unsigned long sent = 0, lost = 0;
unsigned long lastReport = 0;

void setup() {
  Serial.begin(115200);
  if (!mpu.begin()) {
    Serial.println("no MPU6050 at 0x68: check SDA, SCL and VCC");
    while (true) delay(10);
  }
  radio.begin();
  radio.setPayloadSize(sizeof(Packet));
  radio.setPALevel(RF24_PA_LOW);
  radio.openWritingPipe(address);
  radio.stopListening();
  Serial.println("gesture hand: tilt the MPU6050 to drive");
}

void loop() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  float ax = a.acceleration.x, ay = a.acceleration.y, az = a.acceleration.z;

  Packet packet;
  packet.pitch = (int16_t)lround(atan2(-ax, sqrt(ay * ay + az * az)) * DEGREES);
  packet.roll = (int16_t)lround(atan2(ay, az) * DEGREES);

  bool heard = radio.write(&packet, sizeof(packet));
  sent++;
  if (!heard) lost++;

  if (millis() - lastReport >= 1000) {
    lastReport = millis();
    Serial.print("pitch ");
    Serial.print(packet.pitch);
    Serial.print("  roll ");
    Serial.print(packet.roll);
    Serial.print("  sent ");
    Serial.print(sent);
    Serial.print("  lost ");
    Serial.println(lost);
  }
  delay(50);
}
