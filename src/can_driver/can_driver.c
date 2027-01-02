/*******************************************************************************
 * VENDORED FILE - DO NOT EDIT.
 * Source: https://github.com/scalpelspace/can_driver
 * Version: f3266f9 (ref: v0.7.1)
 * Synced by CI tooling.
 *******************************************************************************
 */

/*******************************************************************************
 * @file can_driver.c
 * @brief Low level simplified CAN bus communication drivers.
 *******************************************************************************
 */

/** Includes. *****************************************************************/

#include "can_driver.h"

/** Private functions. ********************************************************/

static int32_t sign_extend_u32(const uint32_t raw_value,
                               const uint8_t length_bits) {
  if (length_bits == 0 || length_bits >= 32)
    return (int32_t)raw_value;
  const uint32_t shift = 32u - length_bits;
  return ((int32_t)(raw_value << shift)) >> shift; // Arithmetic sign-extend.
}

static uint32_t clamp_raw(double physical_value, const uint8_t length_bits,
                          const bool is_signed) {
  // Fixed-width shifts, int is only 16-bit on AVR (1u << 16 is undefined).
  const uint32_t high_raw =
      is_signed ? (UINT32_C(1) << (length_bits - 1)) - 1u
                : ((length_bits == 32) ? UINT32_MAX
                                       : (UINT32_C(1) << length_bits) - 1u);
  const uint32_t low_raw = is_signed ? ~high_raw : 0u; // Two's complement.

  // Compare magnitudes so a single limit check covers both signs. The negative
  // limit is 1 larger than the positive limit when signed, 0 when unsigned.
  const bool is_negative = physical_value < 0.0;
  const double magnitude = is_negative ? -physical_value : physical_value;
  const uint32_t limit = is_negative ? 0u - low_raw : high_raw;

  // Saturate to the integer limits. Where double is 32-bit (AVR) a limit wider
  // than 24 bits rounds up to the next power of 2, converting it back to an
  // integer would wrap.
  if (magnitude >= (double)limit)
    return is_negative ? low_raw : high_raw;
  if (!(magnitude > 0.0))
    return 0u; // Zero or NaN (fails every comparison), casting NaN is undefined.

  // Round half away from zero. Done here as not all C libraries provide
  // llround() (avr-libc), the magnitude always fits in 32 bits at this point.
  uint32_t r = (uint32_t)magnitude;
  if (magnitude - (double)r >= 0.5)
    r++;
  return is_negative ? 0u - r : r; // Two's complement.
}

static uint32_t extract_raw32(const can_signal_t *signal, const uint8_t *data) {
  uint32_t raw_value = 0;

  for (uint32_t i = 0; i < signal->bit_length; ++i) {
    uint32_t byte_index, bit_index; // bit_index: 0 = LSB of that byte.

    if (signal->byte_order == CAN_LITTLE_ENDIAN) {
      // Intel: linear walk across payload.
      const uint32_t pos = signal->start_bit + i;
      byte_index = pos >> 3;
      bit_index = pos & 7u;
    } else {
      // Motorola: MSB-first walk within a byte, then previous byte.
      const uint32_t start_byte = signal->start_bit >> 3;
      const uint32_t start_bit_in_byte = 7u - (signal->start_bit & 7u); // 0..7.
      const uint32_t msb_walk = start_bit_in_byte + i;
      byte_index = start_byte - (msb_walk >> 3);
      bit_index = 7u - (msb_walk & 7u);
    }

    const uint32_t bit = (uint32_t)((data[byte_index] >> bit_index) & 1u);
    raw_value |= (bit << i); // Assemble raw LSB-first.
  }

  return raw_value;
}

static double raw_to_physical(const uint32_t raw_value,
                              const can_signal_t *signal) {
  if (signal->is_signed) {
    return (double)sign_extend_u32(raw_value, signal->bit_length) *
               signal->scale +
           signal->offset;
  }
  // Unsigned: convert directly (a 32-bit raw value may exceed INT32_MAX).
  return (double)raw_value * signal->scale + signal->offset;
}

/** Public functions. *********************************************************/

uint32_t physical_to_raw(double physical_value, const can_signal_t *signal) {
  if (!signal || signal->bit_length == 0 || signal->scale == 0.0) {
    return 0;
  }

  // Clamp physical value to expected range.
  if (physical_value < signal->min_value)
    physical_value = signal->min_value;
  if (physical_value > signal->max_value)
    physical_value = signal->max_value;
  const double scaled = (physical_value - signal->offset) / signal->scale;
  return clamp_raw(scaled, signal->bit_length, signal->is_signed);
}

void pack_signal_raw32(const can_signal_t *signal, uint8_t *data,
                       uint32_t raw_value) {
  if (!signal || !data)
    return;
  if (signal->bit_length == 0)
    return;

  // Mask raw_value to width (safe when bit_length == 32).
  if (signal->bit_length < 32) {
    raw_value &= (UINT32_C(1) << signal->bit_length) - 1u;
  }

  for (uint32_t i = 0; i < signal->bit_length; ++i) {
    uint32_t byte_index, bit_index; // bit_index: 0 = LSB of that byte.

    if (signal->byte_order == CAN_LITTLE_ENDIAN) {
      // Intel: linear walk across payload.
      const uint32_t pos = signal->start_bit + i;
      byte_index = pos >> 3;
      bit_index = pos & 7u;
    } else {
      // Motorola: MSB-first walk within a byte, then previous byte.
      const uint32_t start_byte = signal->start_bit >> 3;
      const uint32_t start_bit_in_byte = 7u - (signal->start_bit & 7u); // 0..7.
      const uint32_t msb_walk = start_bit_in_byte + i;
      byte_index = start_byte - (msb_walk >> 3);
      bit_index = 7u - (msb_walk & 7u);
    }

    const uint8_t bit = (uint8_t)((raw_value >> i) & 1u);

    // Clear then set (safe if buffer is reused between frames).
    data[byte_index] =
        (uint8_t)((data[byte_index] & (uint8_t)~(1u << bit_index)) |
                  (uint8_t)(bit << bit_index));
  }
}

double decode_signal(const can_signal_t *signal, const uint8_t *data) {
  if (!signal || !data)
    return 0.0;
  if (signal->bit_length == 0)
    return 0.0;

  // Phys = raw * scale + offset.
  return raw_to_physical(extract_raw32(signal, data), signal);
}

bool can_message_get_mux_value(const can_message_t *message,
                               const uint8_t *data, uint32_t *out_mux_value) {
  if (!message || !data || !out_mux_value)
    return false;
  if (!message->signals)
    return false;

  for (uint8_t i = 0; i < message->signal_count; ++i) {
    const can_signal_t *signal = &message->signals[i];
    if (signal->mux_role == CAN_MUX_SELECTOR) {
      if (signal->bit_length == 0)
        return false;
      *out_mux_value = extract_raw32(signal, data); // Raw, no scale/offset.
      return true;
    }
  }
  return false; // Message is not multiplexed.
}

bool can_signal_is_active(const can_signal_t *signal,
                          const uint32_t mux_value) {
  if (!signal)
    return false;
  if (signal->mux_role == CAN_MUX_DEPENDENT)
    return (signal->mux_value == mux_value);
  return true; // CAN_MUX_NONE and CAN_MUX_SELECTOR are always active.
}
