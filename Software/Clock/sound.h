/*
 * sound.h
 * Alarm sounds on PWM_OUT (OC0A): tones and noise, made with the Timer0 PWM
 */

#ifndef SOUND_H_
#define SOUND_H_

#define SOUND_BEEP      0       /* beeps */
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

/* silent, PWM_OUT low */
void Sound_Stop(void);

/* melody and volume: called by the scheduler every 6.144 ms */
void Sound_Task(void);

/* one output sample: only for the Timer0 overflow interrupt */
void Sound_Sample(void);

#endif /* SOUND_H_ */
