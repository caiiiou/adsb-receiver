// Receives live ADS-B messages from aircraft at 1090 MHz using an RTL-SDR
// and prints each candidate message as hex.

#include <rtl-sdr.h>
#include <stdint.h>
#include <stdio.h>

// Bytes per read. Each sample is 2 bytes (I and Q), so this is 131,072 samples.
#define BUF_LEN (16 * 16384)

// Converts raw I/Q bytes into signal strength, one value per sample.
void compute_magnitude(const uint8_t *iq, float *mag, int n_samples) {
  for (int k = 0; k < n_samples; k++) {
    // Bytes range from 0 to 255, so subtract 127.5 to center them on zero.
    float I = iq[2 * k];
    I -= 127.5f;
    float Q = iq[2 * k + 1];
    Q -= 127.5f;

    // Squared magnitude. The square root isn't needed to compare strengths.
    mag[k] = I * I + Q * Q;
  }
}

// Reads 112 bits starting at m and packs them into 14 bytes.
// Each bit is 2 samples: high then low is 1, low then high is 0.
void read_bits(const float *m, uint8_t *msg) {
  for (int i = 0; i < 14; i++)
    msg[i] = 0;

  for (int b = 0; b < 112; b++) {
    int bit = m[2 * b] > m[2 * b + 1];
    // Shift the byte left and add the new bit at the end.
    msg[b / 8] = (msg[b / 8] << 1 | bit);
  }
}

// Returns 1 if m looks like the start of a message.
// The preamble has pulses at samples 0, 2, 7 and 9, with silence between them.
int is_preamble(const float *m) {
  // Weakest of the four expected pulses.
  float high = m[0];
  if (m[2] < high)
    high = m[2];
  if (m[7] < high)
    high = m[7];
  if (m[9] < high)
    high = m[9];

  // Strongest of the expected gaps.
  float low = m[1];
  if (m[3] > low)
    low = m[3];
  if (m[4] > low)
    low = m[4];
  if (m[5] > low)
    low = m[5];
  if (m[6] > low)
    low = m[6];
  if (m[8] > low)
    low = m[8];

  // Require a 2x margin to reject most random noise.
  return high > 2 * low;
}

int main(void) {
  rtlsdr_dev_t *dev = NULL;
  uint32_t rate = 2E6;    // 2 samples per microsecond, so 2 per bit
  uint32_t freq = 1090E6; // ADS-B frequency in Hz
  int n_read = 0;         // bytes returned by each read
  static uint8_t buf[BUF_LEN];
  static float mag[BUF_LEN / 2];

  // Open and configure the radio.
  if (rtlsdr_open(&dev, 0) != 0) {
    fprintf(stderr, "Couldn't open the radio\n");
    return 1;
  }

  if (rtlsdr_set_sample_rate(dev, rate) != 0) {
    fprintf(stderr, "Couldn't set the sample rate\n");
    rtlsdr_close(dev);
    return 1;
  }
  if (rtlsdr_set_center_freq(dev, freq) != 0) {
    fprintf(stderr, "Couldn't set the frequency\n");
    rtlsdr_close(dev);
    return 1;
  }
  // 1 = manual gain
  if (rtlsdr_set_tuner_gain_mode(dev, 1) != 0) {
    fprintf(stderr, "Couldn't set tuner gain mode\n");
    rtlsdr_close(dev);
    return 1;
  }
  // Gain is in tenths of a dB, so 496 is 49.6 dB.
  if (rtlsdr_set_tuner_gain(dev, 496) != 0) {
    fprintf(stderr, "Couldn't set tuner gain\n");
    rtlsdr_close(dev);
    return 1;
  }
  // Clear old data before the first read.
  if (rtlsdr_reset_buffer(dev) != 0) {
    fprintf(stderr, "Couldn't reset buffer\n");
    rtlsdr_close(dev);
    return 1;
  }

  // Runs until a read fails or the user presses Ctrl+C.
  while (1) {
    if (rtlsdr_read_sync(dev, buf, BUF_LEN, &n_read) != 0) {
      fprintf(stderr, "Read failed\n");
      break;
    }

    compute_magnitude(buf, mag, n_read / 2);

    // Try every position as a possible message start.
    // A full message is 240 samples: 16 for the preamble + 224 for the bits.
    for (int p = 0; p + 240 <= n_read / 2; p++) {
      if (!is_preamble(&mag[p]))
        continue;
      uint8_t msg[14];
      read_bits(&mag[p + 16], msg); // skip the preamble

      // The first 5 bits are the downlink format. 17 means ADS-B.
      if (msg[0] >> 3 != 17)
        continue;
      for (int i = 0; i < 14; i++)
        printf("%02X", msg[i]);
      printf("\n");
    }
  }
  rtlsdr_close(dev);
}
