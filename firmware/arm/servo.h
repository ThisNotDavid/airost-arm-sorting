#ifndef INC_SERVO_H_
#define INC_SERVO_H_

void setServoAngle(TIM_HandleTypeDef *htim, uint32_t timChannel, uint16_t servoAngle);
void moveToAngle(double servoAngle0, double servoAngle1, double servoAngle2);
void setBaseAngle(double angle);
void setClawAngle(double angle);
void setServos(const double servo[6]);
void getServos(double servo[6]);
void moveToPos(double baseAngle, double x, double y);
void Servo_Init(void);
void checkAngle(void);

#endif
