/*
 * sound.h
 * Alarm sounds on PWM_OUT (OC0A): tones and noise, made with the Timer0 PWM
 */

#ifndef SOUND_H_
#define SOUND_H_

#include <stdbool.h>

#define SOUND_BEEP     0       /* beeps */
#define SOUND_BIRDS     1
#define SOUND_WATER     2
#define SOUND_JOY       3       /* Ode to Joy */
#define SOUND_COUNT     4

#define SOUND_VOLUME_MAX    32

/* starts a sound, it repeats until Sound_Stop(); takes over PWM_OUT.
   fade: not 0 = from quiet up to the volume, volume: 1 ... 32 */
void Sound_Play(unsigned char sound, unsigned char fade, unsigned char volume);

/* changes the volume of the running sound at once, a running fade ends */
void Sound_SetVolume(unsigned char volume);

/* ends the sound without a click, PWM_OUT is low after about 25 ms */
void Sound_Stop(void);

/* silent at once, PWM_OUT low */
void Sound_Off(void);

/* true while a sound plays or dies away: PWM_OUT is in use, no sleep */
bool Sound_IsActive(void);

/* melody and volume: called by the scheduler every 6.144 ms */
void Sound_Task(void);

/* Sound_Sample(), for the Timer0 interrupt only, is in sound_isr.h */

#endif /* SOUND_H_ */
