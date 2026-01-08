#include <Arduino.h>
#include "stepper_initiation.h"
#include "stepper_control.h"
#include "global_declarations.h"

void updateStepper(){

    if (digitalRead(LIMIT_X_PIN) == HIGH){
        digitalWrite(STEP_X_PIN, LOW);
        X_PIN_STATUS = LOW;
        q[0] = LIMIT_X_POSITION;
    }
    if (digitalRead(LIMIT_Y_PIN) == HIGH){
        digitalWrite(STEP_Y_PIN, LOW);
        Y_PIN_STATUS = LOW;
        q[1] = LIMIT_Y_POSITION;
    }
    if (digitalRead(LIMIT_Z_PIN) == HIGH){
        digitalWrite(STEP_Z_PIN, LOW);
        Z_PIN_STATUS = LOW;
        q[2] = LIMIT_Z_POSITION;
    }

    current_time = micros();

    float q1_error = q_target[0]-q[0];
    float q2_error = q_target[1]-q[1];
    float q3_error = q_target[2]-q[2];
    
    if((abs(q1_error) > q1_resolution) && (current_time - X_time_0) >= STEP_DELAY_X){
        X_time_0 = current_time;
        digitalWrite(DIR_X_PIN, (q1_error >= 0) ? LOW : HIGH);

        if (digitalRead(LIMIT_X_PIN) == LOW){
            if(X_PIN_STATUS){
                digitalWrite(STEP_X_PIN, LOW);
                X_PIN_STATUS = LOW;

                if(q1_error>0) q[0]+=q1_resolution/2;
                else if(q1_error<0) q[0]-=q1_resolution/2;
            }
            else if(!X_PIN_STATUS){
                digitalWrite(STEP_X_PIN, HIGH);
                X_PIN_STATUS = HIGH;

                if(q1_error>0) q[0]+=q1_resolution/2;
                else if(q1_error<0) q[0]-=q1_resolution/2;
            }
        }
        else if (digitalRead(LIMIT_X_PIN) == HIGH){
            digitalWrite(STEP_X_PIN, LOW);
            X_PIN_STATUS = LOW;
            q[0] = LIMIT_X_POSITION;
        }
        
        
    }

    if((abs(q2_error) > q2_resolution) && (current_time - Y_time_0) >= STEP_DELAY_Y){
        Y_time_0 = current_time;
        
        digitalWrite(DIR_Y_PIN, (q2_error >= 0) ? HIGH : LOW);

        if(digitalRead(LIMIT_Y_PIN)==LOW){
            if(Y_PIN_STATUS){
                digitalWrite(STEP_Y_PIN, LOW);
                Y_PIN_STATUS = LOW;

                if(q2_error>0) q[1] += q2_resolution/2;
                else if(q2_error<0) q[1] -= q2_resolution/2;
            }
            else if(!Y_PIN_STATUS){
                digitalWrite(STEP_Y_PIN, HIGH);
                Y_PIN_STATUS = HIGH;

                if(q2_error>0) q[1] += q2_resolution/2;
                else if(q2_error<0) q[1] -= q2_resolution/2;
            }
        }
        else if (digitalRead(LIMIT_Y_PIN) == HIGH){
            digitalWrite(STEP_Y_PIN, LOW);
            Y_PIN_STATUS = LOW;
            q[1] = LIMIT_Y_POSITION;
        }
        
        
    }

    if((abs(q3_error) > q3_resolution) && (current_time - Z_time_0) >= STEP_DELAY_Z){
        Z_time_0 = current_time;
        
        digitalWrite(DIR_Z_PIN, (q3_error >= 0) ? LOW : HIGH);

        if(digitalRead(LIMIT_Z_PIN) == LOW){
            if(Z_PIN_STATUS){
                digitalWrite(STEP_Z_PIN, LOW);
                Z_PIN_STATUS = LOW;

                if(q3_error>0) q[2] += q3_resolution/2;
                else if(q3_error<0) q[2] -= q3_resolution/2;
            }
            else if(!Z_PIN_STATUS){
                digitalWrite(STEP_Z_PIN, HIGH);
                Z_PIN_STATUS = HIGH;

                if(q3_error>0) q[2] += q3_resolution/2;
                else if(q3_error<0) q[2] -= q3_resolution/2;
            }
        }
        else if (digitalRead(LIMIT_Z_PIN) == HIGH){
            digitalWrite(STEP_Z_PIN, LOW);
            Z_PIN_STATUS = LOW;
            q[2] = LIMIT_Z_POSITION;
        }
        
        
    }
}

void updateStepper2(){

    float q1_error = q_target[0]-q[0];
    if(abs(q1_error) > q1_resolution){
        digitalWrite(DIR_X_PIN, (q1_error >= 0) ? LOW : HIGH);
        digitalWrite(STEP_X_PIN, HIGH);
        delayMicroseconds(STEP_DELAY_X);
        digitalWrite(STEP_X_PIN, LOW);
        delayMicroseconds(STEP_DELAY_X);

        if(q1_error>0) q[0]+=q1_resolution;
        else if(q1_error<0) q[0]-=q1_resolution;
        
    }

    float q2_error = q_target[1]-q[1];
    if(abs(q2_error) > q2_resolution){
        digitalWrite(DIR_Y_PIN, (q2_error >= 0) ? HIGH : LOW);
        digitalWrite(STEP_Y_PIN, HIGH);
        delayMicroseconds(STEP_DELAY_Y);
        digitalWrite(STEP_Y_PIN, LOW);
        delayMicroseconds(STEP_DELAY_Y);

        if(q2_error>0) q[1]+=q2_resolution;
        else if(q2_error<0) q[1]-=q2_resolution;
        
    }

    float q3_error = q_target[2]-q[2];
    if(abs(q3_error) > q3_resolution){
        digitalWrite(DIR_Z_PIN, (q3_error >= 0) ? LOW : HIGH);
        digitalWrite(STEP_Z_PIN, HIGH);
        delayMicroseconds(STEP_DELAY_Z);
        digitalWrite(STEP_Z_PIN, LOW);
        delayMicroseconds(STEP_DELAY_Z);

        if(q3_error>0) q[2]+=q3_resolution;
        else if(q3_error<0) q[2]-=q3_resolution;
        
    }
}

void moveSteppersToAngle(){

    long stepsNeeded[3];
    long stepsDone[3] = {0,0,0};

    // Compute total steps required for each motor
    stepsNeeded[0] = angleToSteps(q_target[0] - q[0], STEPS_PER_REV_X);
    stepsNeeded[1] = angleToSteps(q_target[1] - q[1], STEPS_PER_REV_Y);
    stepsNeeded[2] = angleToSteps(q_target[2] - q[2], STEPS_PER_REV_Z);

    Serial.println(stepsNeeded[2]);

    // Set direction pins
    digitalWrite(DIR_X_PIN, (stepsNeeded[0] >= 0) ? LOW : HIGH);
    digitalWrite(DIR_Y_PIN, (stepsNeeded[1] >= 0) ? HIGH : LOW);
    digitalWrite(DIR_Z_PIN, (stepsNeeded[2] >= 0) ? LOW : HIGH);

    // Convert to absolute
    stepsNeeded[0] = abs(stepsNeeded[0]);
    stepsNeeded[1] = abs(stepsNeeded[1]);
    stepsNeeded[2] = abs(stepsNeeded[2]);

    unsigned long lastStep_X = micros();
    unsigned long lastStep_Y = micros();
    unsigned long lastStep_Z = micros();

    // ------------------ Main stepping loop ------------------
    while (true) 
    {
        unsigned long now = micros();

        bool doneX = (stepsDone[0] >= stepsNeeded[0]);
        bool doneY = (stepsDone[1] >= stepsNeeded[1]);
        bool doneZ = (stepsDone[2] >= stepsNeeded[2]);

        if (doneX && doneY && doneZ) break;

        // ------------ Motor X ------------
        if (!doneX && (now - lastStep_X >= STEP_DELAY_X)) {
            digitalWrite(STEP_X_PIN, HIGH);
            delayMicroseconds(2);
            digitalWrite(STEP_X_PIN, LOW);
            stepsDone[0]++;
            lastStep_X = now;
        }

        // ------------ Motor Y ------------
        if (!doneY && (now - lastStep_Y >= STEP_DELAY_Y)) {
            digitalWrite(STEP_Y_PIN, HIGH);
            delayMicroseconds(2);
            digitalWrite(STEP_Y_PIN, LOW);
            stepsDone[1]++;
            lastStep_Y = now;
        }

        // ------------ Motor Z ------------
        if (!doneZ && (now - lastStep_Z >= STEP_DELAY_Z)) {
            digitalWrite(STEP_Z_PIN, HIGH);
            delayMicroseconds(2);
            digitalWrite(STEP_Z_PIN, LOW);
            stepsDone[2]++;
            Serial.println(stepsDone[2]);
            lastStep_Z = now;
        }
    }

    // Update q to final target position
    q[0] = q_target[0];
    q[1] = q_target[1];
    q[2] = q_target[2];
}