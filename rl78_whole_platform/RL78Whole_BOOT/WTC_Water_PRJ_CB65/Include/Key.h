

#ifndef KEY_H
#define KEY_H


typedef enum
{
	NoPress,
	ShortPress,
	LongPress,
}	PressType;


extern PressType GetPressType(void);

extern void KeyProcess(void);

#endif


