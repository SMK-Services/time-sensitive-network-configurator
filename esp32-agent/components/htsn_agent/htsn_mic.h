/* INMP441 I2S microphone capture for esp32-01 (own I2S1 bus, separate from the
 * speaker's I2S0).
 *
 * Wiring:
 *   VDD  -> 3.3V      GND -> GND      L/R -> GND (left channel)
 *   SCK  -> GPIO12    WS  -> GPIO15    SD  -> GPIO13
 *
 * `htsn_mic_listen(ms)` records ~ms of audio, wraps it in a 16-bit PCM WAV and
 * POSTs it to the brain's STT endpoint (STT_URL). The brain transcribes it,
 * asks the local LLM for a reply and speaks it (conversation loop).
 */
#ifndef HTSN_MIC_H
#define HTSN_MIC_H

#include <stdbool.h>

void htsn_mic_init(void);
bool htsn_mic_ready(void);
bool htsn_mic_capturing(void);   /* true while actively recording a clip */
void htsn_mic_listen(int ms);   /* queue a capture (non-blocking) */

#endif /* HTSN_MIC_H */
