#include <rtl-sdr.h>
#include <stdint.h>
#include <stdio.h>

#define BUF_LEN (16 * 16384)

void compute_magnitude(const uint8_t *iq, float *mag, int n_samples) {
  for (int k = 0; k < n_samples; k++) {
    float I = iq[2 * k];
    I -= 127.5f;
    float Q = iq[2 * k + 1];
    Q -= 127.5;

    mag[k] = I * I + Q * Q;
  }
}

void read_bits(const float *m, uint8_t *msg) {
  for (int i = 0; i < 14; i++)
    msg[i] = 0;

  for (int b = 0; b < 112; b++) {
    int bit = m[2 * b] > m[2 * b + 1];
    msg[b / 8] = (msg[b / 8] << 1 | bit);
  }
}

int is_preamble(const float *m) {
  float high = m[0];
  if (m[2] < high)
    high = m[2];
  if (m[7] < high)
    high = m[7];
  if (m[9] < high)
    high = m[9];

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

  return high > 2 * low;
}

int main(void) {
  rtlsdr_dev_t *dev = NULL;
  uint32_t rate = 2E6;
  uint32_t freq = 1090E6;
  int n_read = 0;
  static uint8_t buf[BUF_LEN];
  static float mag[BUF_LEN / 2];

  if (rtlsdr_open(&dev, 0) != 0) {

    fprintf(stderr, "Couldn't open the radio\n");
    return 1;
  }

  if (rtlsdr_set_sample_rate(dev, rate) != 0) {
    fprintf(stderr, "Couldn't set the sample rate\n");
    return 1;
  }
  if (rtlsdr_set_center_freq(dev, freq) != 0) {
    fprintf(stderr, "Couldn't set the frequency\n");
    return 1;
  }
  if (rtlsdr_set_tuner_gain_mode(dev, 1) != 0) {
    fprintf(stderr, "Couldn't set tuner gain mode\n");
    return 1;
  }
  if (rtlsdr_set_tuner_gain(dev, 496) != 0) {
    fprintf(stderr, "Couldn't set tuner gain\n");
    return 1;
  }
  if (rtlsdr_reset_buffer(dev) != 0) {
    fprintf(stderr, "Couldn't reset buffer");
    return 1;
  }

  while (1) {
    if (rtlsdr_read_sync(dev, buf, BUF_LEN, &n_read) != 0) {
      fprintf(stderr, "Read failed\n");
      break;
    }

    compute_magnitude(buf, mag, n_read / 2);
    for (int p = 0; p + 240 < n_read / 2; p++) {
      if (!is_preamble(&mag[p]))
        continue;
      uint8_t msg[14];
      read_bits(&mag[p + 16], msg);

      if (msg[0] >> 3 != 17)
        continue;
      for (int i = 0; i < 14; i++)
        printf("%02X", msg[i]);
      printf("\n");
    }
  }
  rtlsdr_close(dev);
}
