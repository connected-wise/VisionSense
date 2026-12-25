/* SPDX-License-Identifier: Apache-2.0 */
/* Added to the common linker script. The last KB of the SRAM belongs to the record that survives a reset (src/keep.h). */
ASSERT(_bss_end <= 0x20017c00, "the variables reach into the record that survives a reset")
ASSERT(_image_size <= 110K, "the image does not fit into a slot, see src/boot/slots.h")
