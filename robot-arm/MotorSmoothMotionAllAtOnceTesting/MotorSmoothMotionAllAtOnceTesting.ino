// Motor 1 Pin Definitions (yaw, same pins as src/config.h)
const int stepPin1 = 5; 
const int dirPin1 = 6;  

// Motor 2 Pin Definitions (shoulder, same pins as src/config.h)
const int stepPin2 = 10; 
const int dirPin2 = 9;  

// Motor 3 Pin Definitions (elbow, same pins as src/config.h)
const int stepPin3 = 8; 
const int dirPin3 = 7;  

// Motor 4 Pin Definitions (wrist, same pins as src/config.h)
const int stepPin4 = 26; 
const int dirPin4 = 27;  

// Motor 5 Pin Definitions (roll, same pins as src/config.h)
const int stepPin5 = 28; 
const int dirPin5 = 29;  

// 1.75x RANGE PRESERVED: Master loop runs for 5600 steps total
const int totalMasterSteps = 5600; 

// Scaled targets for secondary motors (Base 800 * 1.75 = 1400)
const int baseSecondarySteps = 1400;  // Motors 2, 3, 5 take 1400 steps
const int motor4TargetSteps = 1050;   // Motor 4 takes 0.75x of that (1050 steps)

// 1.5x SPEED ADJUSTMENT: 133 microseconds per pulse half-cycle
const int stepDelay = 133; 

void setup() {
  pinMode(stepPin1, OUTPUT); pinMode(dirPin1, OUTPUT);
  pinMode(stepPin2, OUTPUT); pinMode(dirPin2, OUTPUT);
  pinMode(stepPin3, OUTPUT); pinMode(dirPin3, OUTPUT);
  pinMode(stepPin4, OUTPUT); pinMode(dirPin4, OUTPUT);
  pinMode(stepPin5, OUTPUT); pinMode(dirPin5, OUTPUT);
}

void loop() {
  // ========================================================
  // PHASE 1: ALL MOTORS SIMULTANEOUSLY GO FORWARD
  // ========================================================
  
  // Directions preserved
  digitalWrite(dirPin1, HIGH); 
  digitalWrite(dirPin2, HIGH); 
  digitalWrite(dirPin3, LOW);  
  digitalWrite(dirPin4, LOW);   
  digitalWrite(dirPin5, HIGH);  

  // Track the precise step distribution for Motor 4
  int lastMotor4Step = 0;

  // Master loop running all motors together
  for (int stepCount = 0; stepCount < totalMasterSteps; stepCount++) {
    
    // Motor 1 fires on EVERY single step (5600 steps total)
    digitalWrite(stepPin1, HIGH);
    
    // Motors 2, 3, 5 fire on EVERY 4th step (1400 steps total)
    if (stepCount % 4 == 0) {
      digitalWrite(stepPin2, HIGH);
      digitalWrite(stepPin3, HIGH);
      digitalWrite(stepPin5, HIGH);
    }
    
    // Motor 4 dynamic fractional distribution (1050 steps total over 5600 master steps)
    int currentMotor4Step = ( (long)stepCount * motor4TargetSteps ) / totalMasterSteps;
    if (currentMotor4Step != lastMotor4Step) {
      digitalWrite(stepPin4, HIGH);
      lastMotor4Step = currentMotor4Step;
    }
    
    delayMicroseconds(stepDelay); 
    
    // Pull all step pins LOW to complete the pulse cycle
    digitalWrite(stepPin1, LOW);
    digitalWrite(stepPin2, LOW);
    digitalWrite(stepPin3, LOW);
    digitalWrite(stepPin4, LOW);
    digitalWrite(stepPin5, LOW);
    
    delayMicroseconds(stepDelay); 
  }
  
  delay(1500); // Pause while fully extended together
  

  // ========================================================
  // PHASE 2: ALL MOTORS SIMULTANEOUSLY RETURN BACKWARD
  // ========================================================
  
  // Set Directions for Backward Wave (All inverted)
  digitalWrite(dirPin1, LOW); 
  digitalWrite(dirPin2, LOW); 
  digitalWrite(dirPin3, HIGH); 
  digitalWrite(dirPin4, HIGH);  
  digitalWrite(dirPin5, LOW);   

  // Reset the fractional tracker for the return trip
  lastMotor4Step = 0;

  // Master loop running all motors back home together
  for (int stepCount = 0; stepCount < totalMasterSteps; stepCount++) {
    
    // Motor 1 fires on EVERY single step (5600 steps total)
    digitalWrite(stepPin1, HIGH);
    
    // Motors 2, 3, 5 fire on EVERY 4th step (1400 steps total)
    if (stepCount % 4 == 0) {
      digitalWrite(stepPin2, HIGH);
      digitalWrite(stepPin3, HIGH);
      digitalWrite(stepPin5, HIGH);
    }
    
    // Motor 4 dynamic fractional distribution
    int currentMotor4Step = ( (long)stepCount * motor4TargetSteps ) / totalMasterSteps;
    if (currentMotor4Step != lastMotor4Step) {
      digitalWrite(stepPin4, HIGH);
      lastMotor4Step = currentMotor4Step;
    }
    
    delayMicroseconds(stepDelay); 
    
    // Pull all step pins LOW to complete the pulse cycle
    digitalWrite(stepPin1, LOW);
    digitalWrite(stepPin2, LOW);
    digitalWrite(stepPin3, LOW);
    digitalWrite(stepPin4, LOW);
    digitalWrite(stepPin5, LOW);
    
    delayMicroseconds(stepDelay); 
  }
  
  delay(2000); // Pause at home base before repeating the cycle
}