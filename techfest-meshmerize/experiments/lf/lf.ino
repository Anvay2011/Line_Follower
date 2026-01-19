void lineFollowP() {
  // Read sensors (invert so black line = 1)
  for (int i = 0; i < NUM_SENSORS; i++) {
    sensorValues[i] = !digitalRead(sensorPins[i]);
  }

  // Symmetric weights (center = 0)
  const int weights[8] = { -3500, -2500, -1500, -500, 500, 1500, 2500, 3500 };

  long weightedSum = 0;
  int activeCount = 0;

  for (int i = 0; i < 8; i++) {
    if (sensorValues[i]) {
      weightedSum += weights[i];
      activeCount++;
    }
  }
ighted average gives error directly (-3500 .. +3500)
  int error = (int)(weightedSum / activeCount);
  lastKnownError = error;

  // -------- STRAIGHT DEADZONE --------
  if (abs(error) <= CENTER_DEADZONE) {
    applyMotors(baseSpeed, baseSpeed);
    return;
  }

  // -------- Only center sensors active -> go straight --------
  bool onlyCenter = sensorValues[CENTER_LOW_INDEX] && sensorValues[CENTER_HIGH_INDEX];
  if (onlyCenter) {
    for (int i = 0; i < 8; i++) {
      if (i != CENTER_LOW_INDEX && i != CENTER_HIGH_INDEX && sensorValues[i]) {
        onlyCenter = false;
        break;
      }
    }
  }
  if (onlyCenter) {
    applyMotors(baseSpeed, baseSpeed);
    return;
  }

  // -------- PURE P CONTROL --------
  // Normalize error to [-1..1]
  float normError = (float)error / 3500.0f;

  // Good starting Kp (much smaller than your huge Kp)
  // If it oscillates: reduce Kp
  // If it turns too slowly: increase Kp
  const float KP = 0.9f;

  // Convert to PWM correction
  int correctionLimit = baseSpeed - 40;   // allow turning range
  if (correctionLimit < 40) correctionLimit = 40;

  int correction = (int)(KP * normError * correctionLimit);

  // outer sensors -> boost correction slightly
  if (sensorValues[0] || sensorValues[7]) {
    correction = (int)(correction * 1.25f);
  }

  correction = constrain(correction, -correctionLimit, correctionLimit);

  // Motor speeds
  int leftSpeed  = baseSpeed - correction;
  int rightSpeed = baseSpeed + correction;

  // Low limit safety (your minSpeed might block turning)
  int lowLimit = min(minSpeed, baseSpeed / 3);
  lowLimit = max(20, lowLimit);

  leftSpeed  = constrain(leftSpeed, lowLimit, 255);
  rightSpeed = constrain(rightSpeed, lowLimit, 255);

  applyMotors(leftSpeed, rightSpeed);
}
