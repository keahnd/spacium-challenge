unsigned long last_print_time = 0;

float IN_KP = 8;
float IN_KI = 5;
float IN_KD = 0;
float integral_error = 0;
float last_error = 0;
unsigned long last_pid_time = 0;
float MAX_INTEGRAL = 50;
float MAX_PWM = 255;
unsigned long pid_interval_ms = 10;  // control loop rate

float OUT_KP = 12;
float OUT_KI = 0;
float OUT_KD = 3;
float out_integral_error = 0;
float out_last_error = 0;
unsigned long last_out_pid_time = 0;
float MAX_OUT_INTEGRAL = 0;
unsigned long out_pid_interval_ms = 100;  // control loop rate

int goal_ticks = 0;
int goal_rpm = 0;
int current_ticks = 0;
int pwm = 0;

float attitude_error = 0;
float curr_rot_rate = 0;

int TICKS_PER_REV = 48;
volatile long tick_interval = 0;
unsigned long last_rpm_time = 0;
unsigned long rpm_interval_ms = 50;  // measurement window
float current_rpm = 0;
float MAX_TICKS = 40; // motor's no-load max

void setup() {
  // Configure digital pins as output
  pinMode(9, OUTPUT);
  pinMode(10, OUTPUT);
  // Channel A (pin 2) and Channel B(pin 3) for encoder
  pinMode(2, INPUT);
  pinMode(3, INPUT);
  attachInterrupt(digitalPinToInterrupt(2), updateTick, RISING);
  // Set baud rate for serial connection
  Serial.begin(9600); 
  Serial.setTimeout(50);
}

void updateTick() {
  int channel_b = digitalRead(3);
  if (channel_b == LOW) {
    tick_interval -= 1;
  } else if (channel_b == HIGH) {
    tick_interval += 1;
  }
}

// Takes a Goal RPM and current RPM and calculates, PID, the desired PWM value
int rpm_pid(float goal_rpm, float curr_rpm) {
  float error = goal_rpm - curr_rpm;
  integral_error += error * (pid_interval_ms/1000.0);
  integral_error = clip(integral_error, MAX_INTEGRAL);
  float deriv_error = (error-last_error) / (pid_interval_ms/1000.0);

  float output = clip(IN_KP * error + IN_KI * integral_error + IN_KD * deriv_error, MAX_PWM);
  last_error = error;
  
  return (int)output;
}

// Takes the current attitude error and rotational rate and calculates a desired wheel speed
void calc_new_goal(float att_err, float curr_rate) {
  float rpm_command = OUT_KP * (att_err) + OUT_KD * (curr_rate);
  goal_rpm = (int)rpm_command;
  goal_ticks = (int)(clip((goal_rpm / 60000.0 * TICKS_PER_REV * rpm_interval_ms), MAX_TICKS));
}

float calc_curr_rpm() {
  float rpm = ((float)current_ticks / TICKS_PER_REV) * (60000.0 / rpm_interval_ms);
  return rpm;
}

float clip(float value, float max_value) {
  if (value > max_value) {
    return max_value;
  } else if (value < -max_value) {
    return -max_value;
  } else {
    return value;
  }
}

// Takes a PWM value and sets the ouput pin
void set_motor_speed(int pwm) {
  if (pwm == 0){
    digitalWrite(9, LOW);
    digitalWrite(10, LOW);
  }

  if (pwm > 0) {
    analogWrite(9, abs(pwm));
    digitalWrite(10, LOW);
  }

  if (pwm < 0) {
    analogWrite(10, abs(pwm));
    digitalWrite(9, LOW);
  }
}

void loop() {
  // Print Encoder data
  unsigned long now = millis();

  // Check for serial data
  if (Serial.available() > 0) {
    attitude_error = Serial.parseFloat();
    curr_rot_rate = Serial.parseFloat();
    // Serial.print("GOT:");
    // Serial.print(attitude_error);
    // Serial.print(",");
    // Serial.println(curr_rot_rate);
  }

  // Calculate Goal Ticks
  if (now - last_out_pid_time >= out_pid_interval_ms) {
    calc_new_goal(attitude_error, curr_rot_rate);
    last_out_pid_time = now;
  }

  // Calculate current RPM
  if (now - last_rpm_time >= rpm_interval_ms) {
    if (abs(tick_interval) < MAX_TICKS)
    {
      current_ticks = tick_interval;
    }
    tick_interval = 0;
    last_rpm_time = now;
  }

  // PID control for RPM - sets wheel speed
  if (now - last_pid_time >= pid_interval_ms) {
    if (goal_ticks == 0) {
      set_motor_speed(0);
    } else {
      pwm = rpm_pid(goal_ticks, current_ticks);
      set_motor_speed(pwm);
    }
    last_pid_time = now;
  }

  // Print values
  if (now - last_print_time >= 100) {
    current_rpm = calc_curr_rpm();
    Serial.print(current_ticks);
    Serial.print(",");
    Serial.print(goal_ticks);
    Serial.print(",");
    Serial.println(pwm);  // println adds the newline terminator
    
    last_print_time = now;
  }
}
