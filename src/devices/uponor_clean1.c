/** @file
    Uponor Clean 1 wastewater treatment unit - 868.2 MHz radio link.

    Copyright (C) 2026 Andy B

    This program is free software; you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation; either version 2 of the License, or
    (at your option) any later version.
*/

/**
Uponor Clean 1 - 868.2 MHz link between the outer (tank) unit and the indoor
info panel.

The radio is a Nordic nRF9E5 (nRF905 radio + 8051). The 8051 has no boot
memory of its own - its firmware is served by the unit's main MCU at boot, so
the whole protocol was recovered from the main MCU's firmware. Full derivation:
https://github.com/andy778/UClean1

Frame (confirmed from firmware and live captures):

    [preamble] [address EA EA EA EA, 4B] [payload 32B] [CRC-16 2B]

- 50 kbps data, Manchester-coded on air as 100 kchip/s (a PHY effect; neither
  firmware does Manchester in software).
- Channel 117 = 868.2 MHz.
- CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over address+payload,
  big-endian trailer (the nRF905 hardware CRC). Gates every decode.
- A second, application-layer CRC-16/CCITT-FALSE sits inside the payload, right
  after the message body (see below). It is checked as well.

The payload is a small messaging protocol, not analog telemetry - the panel has
only 5 alarm symbols + an OK/status LED, and that is all the radio carries:

    [0]          12 + N      length: counts bytes [1] .. [12+N] (tag .. CRC)
    [1..2]       CC 6E       constant tag
    [3]          ctrl        bits 7-6: 0x40 message, 0x80 ACK, 0x00 command
                             reply (not ACKed); bits 5-4: number of extra bytes
                             after the IDs (unused, 0); bits 3-0 always 1111
                             when sent => 0x4F message, 0x8F ACK, 0x0F reply
    [4..6]       node_dst    recipient's 3-byte node ID
    [7..9]       node_src    sender's 3-byte node ID (an ACK swaps src and dst)
    [10]         N           message-body length
    [11..10+N]   body        N=0 ACK, N=1 heartbeat (0x24), N=2 alarm [type,state];
                             commands and replies, see below
    [11+N..12+N] crc         CRC-16/CCITT-FALSE (init 0xFFFF), big-endian, over
                             bytes [2] .. [10+N] (the CC tag byte is not covered)
    [13+N..31]   stale       leftover TX buffer, NOT data (varies run-to-run;
                             both CRCs still pass)

Alarm body = [type, state], state 0/1 = clear/active. Which alarms drive each
type (from the firmware; an alarm frame is sent on every change, and all five
are sent as clear at boot):

    0x20 chemical_low      E021
    0x21 high_water        E031 tank, E032 outlet, E033 pump station
    0x22 device_fault      E040-E045 compressor / MV1-MV5, E047 EEPROM error
    0x23 sludge_reminder   E051
    0x26 gsm_fault         E012 (GSM modem / SIM fault)

0x24 is the heartbeat, not an alarm. E011 (no radio link) is not sent.
Seen on air: heartbeat, ACK, all five alarm types with state=0 (power-up
burst), chemical_low with state=1, and the replies to five read commands.

Node IDs are stable per device (outer unit C0 23 4B, indoor panel 80 0D 6E).
The first ID in a frame is the recipient, the second the sender. The sender's
node ID is reported as "id", because the nRF905 address is a firmware constant
and so is the same on every unit.

Format string (payload, after the address):

    LEN:8h TAG:16h CTRL:8h DST:24h SRC:24h N:8h BODY:N*8h CRC:16h

The unit also answers radio commands, from any sender ID (no pairing): a
message whose body is [cmd, params...] gets an ACK and then a reply with ctrl
0x0F, sent to the commanding ID. The unit never volunteers the cycle counter
or phase; they are only available this way (or over its serial port). Read
commands confirmed on air (a reply's first body byte names it):

    cmd 0x03 -> 0x42 status    [service, cycle, phase, timer u32] (field
                               meaning from firmware, not yet confirmed)
    cmd 0x07 -> 0x43 inputs    [J4 input bits]
    cmd 0x08 -> 0x44 outputs   [output bits: 0 compressor, 1-5 MV1-MV5]
    cmd 0x0C -> 0x45 batches   [batch counter u16, batches with E021 u16]
    cmd 0x0F -> 0x46 sludge    [sludge counter u16, sludge limit u16]

Values are big-endian. The batch counter is the display's cycle counter
(confirmed against the display). Captured replies, message parts:

    status   14cc6e0f5a5a01c0234b08420102010000017ddd3c
    batches  11cc6e0f5a5a01c0234b0545056c001621b5
    inputs   0ecc6e0f5a5a01c0234b0243002087
    outputs  0ecc6e0f5a5a01c0234b0244218d53
    sludge   11cc6e0f5a5a01c0234b0546007f03206ad7

Example payloads. The heartbeat is a verbatim capture. In the chem_low
payload the message part matches a capture; its tail is stale buffer:

    heartbeat:  0dcc6e4f800d6ec0234b0124b9c635bd3ff2f4b8abdc5effd177bff72fff6fef
    chem_low:   0ecc6e4f800d6ec0234b0220006566bd3ff2f4baabde5fbfd17fbff72fff6fef

Message parts (up to the app CRC) of captured alarm frames, all verbatim:

    chemical_low=0     0ecc6e4f800d6ec0234b0220006566
    high_water=0       0ecc6e4f800d6ec0234b0221005657
    device_fault=0     0ecc6e4f800d6ec0234b0222000304
    sludge_reminder=0  0ecc6e4f800d6ec0234b0223003035
    gsm_fault=0        0ecc6e4f800d6ec0234b022600cfc0
    chemical_low=1     0ecc6e4f800d6ec0234b0220017547

Byte-by-byte, the "chem_low" frame above:

    0e cc 6e 4f 80 0d 6e c0 23 4b 02 20 00 65 66 bd ...
    |  \___/ |  \______/ \______/ |  \___/ \___/ \________/
    |    |   |     |        |     |    |     |        `-- stale buffer, not data
    |    |   |     |        |     |    |     `-- app CRC over payload[2..12] = 0x6566
    |    |   |     |        |     |    `-- body: type=0x20 (chemical_low), state=0x00 (clear)
    |    |   |     |        |     `-- N = 2 (body length)
    |    |   |     |        `-- node_src = C0 23 4B (outer unit)
    |    |   |     `-- node_dst = 80 0D 6E (indoor panel)
    |    |   `-- ctrl = 0x4F -> message (0x8F would be an ACK)
    |    `-- constant tag CC 6E
    `-- LEN = 12 + N = 0x0e

Needs a sample rate of at least 1 MS/s (-s 1000k): the Manchester half-bit is
10 us. Tune ~150 kHz low so the carrier clears the RTL-SDR DC spike, e.g.

    rtl_433 -f 868.05M -s 1000k

The default FSK pulse detector decodes both packets; -Y classic does not
(it fragments the weaker far-unit packet).

Flex-decoder equivalent (no C decoder):
  rtl_433 -f 868.05M -s 1000k \
    -X 'n=uclean1,m=FSK_MC_ZEROBIT,s=10,r=100,bits>=200,invert'
*/

#include "decoder.h"

// Raw line rate 100 kbps => 10 us/bit; the Manchester half-bit is 10 us, so the
// ZEROBIT slicer uses short == long == 10 us.
#define UCLEAN1_BIT_US 10

// Frame = [ADDRESS 4][PAYLOAD 32][CRC-16 2], anchored on the nRF905 address.
static uint8_t const uclean1_addr[] = {0xea, 0xea, 0xea, 0xea};

#define UCLEAN1_ADDR_LEN    4
#define UCLEAN1_PAYLOAD_LEN 32
#define UCLEAN1_CRC_LEN     2
#define UCLEAN1_FRAME_LEN   (UCLEAN1_ADDR_LEN + UCLEAN1_PAYLOAD_LEN + UCLEAN1_CRC_LEN) // 38
#define UCLEAN1_NODE_LEN    3
#define UCLEAN1_APP_CRC_LEN 2

// Payload offsets (see the frame map in the file header).
#define UCLEAN1_OFF_TAG      1  // constant tag CC 6E
#define UCLEAN1_OFF_CTRL     3  // ctrl: 0x4F message / 0x8F ACK
#define UCLEAN1_OFF_NODE_DST 4  // recipient node ID, 3 bytes
#define UCLEAN1_OFF_NODE_SRC 7  // sender node ID, 3 bytes
#define UCLEAN1_OFF_MSGLEN   10 // N = message-body length; payload[0] = 12 + N
#define UCLEAN1_OFF_MSGTYPE  11 // body[0] = type (0x20-0x26 alarm, 0x24 heartbeat)
#define UCLEAN1_OFF_MSGSTATE 12 // body[1] = state 0/1 (alarm frames, N >= 2)
#define UCLEAN1_OFF_CRC_FROM 2  // application CRC covers payload[2] .. payload[10+N]

static void bytes_to_hex(char *dst, uint8_t const *src, unsigned len)
{
    for (unsigned i = 0; i < len; ++i)
        snprintf(dst + i * 2, 3, "%02x", src[i]);
}

static int uponor_clean1_decode(r_device *decoder, bitbuffer_t *bitbuffer)
{
    int ret    = DECODE_ABORT_EARLY;
    int events = 0;

    for (unsigned row = 0; row < bitbuffer->num_rows; ++row) {
        unsigned row_bits = bitbuffer->bits_per_row[row];

        // FSK_PULSE_MANCHESTER_ZEROBIT already Manchester-decoded the row.
        if (row_bits < UCLEAN1_FRAME_LEN * 8) {
            ret = DECODE_ABORT_LENGTH;
            continue;
        }

        // The ZEROBIT slicer phase-locks on a leading zero bit, so the address
        // can land at any bit offset - bitbuffer_search finds it. Its output
        // polarity depends on which Manchester convention matched, so if the
        // anchor is not found, invert the whole buffer and try once more.
        unsigned pos = bitbuffer_search(bitbuffer, row, 0,
                uclean1_addr, sizeof(uclean1_addr) * 8);
        int inverted = 0;
        if (pos >= row_bits) {
            bitbuffer_invert(bitbuffer);
            inverted = 1;
            pos      = bitbuffer_search(bitbuffer, row, 0,
                    uclean1_addr, sizeof(uclean1_addr) * 8);
        }
        if (pos >= row_bits) {
            if (inverted)
                bitbuffer_invert(bitbuffer); // restore for the next row
            decoder_log(decoder, 2, __func__, "address EAEAEAEA not found");
            ret = DECODE_ABORT_EARLY;
            continue;
        }
        if (pos + UCLEAN1_FRAME_LEN * 8 > row_bits) {
            if (inverted)
                bitbuffer_invert(bitbuffer);
            ret = DECODE_ABORT_LENGTH;
            continue;
        }

        uint8_t frame[UCLEAN1_FRAME_LEN] = {0};
        bitbuffer_extract_bytes(bitbuffer, row, pos, frame, UCLEAN1_FRAME_LEN * 8);

        if (inverted)
            bitbuffer_invert(bitbuffer); // restore for the next row

        // nRF905 hardware CRC-16 over ADDRESS+PAYLOAD. Gates the decode.
        uint16_t crc_calc = crc16(frame, UCLEAN1_ADDR_LEN + UCLEAN1_PAYLOAD_LEN, 0x1021, 0xffff);
        uint16_t crc_recv = (frame[UCLEAN1_ADDR_LEN + UCLEAN1_PAYLOAD_LEN] << 8) | frame[UCLEAN1_ADDR_LEN + UCLEAN1_PAYLOAD_LEN + 1];
        if (crc_calc != crc_recv) {
            decoder_log(decoder, 2, __func__, "CRC-16 mismatch");
            ret = DECODE_FAIL_MIC;
            continue;
        }

        uint8_t const *payload = &frame[UCLEAN1_ADDR_LEN];

        // The nRF905 address is a hardcoded constant in the firmware image, so
        // it is identical on every unit and useless as an identifier. The
        // sender's 3-byte node ID is the per-device value (stable across
        // captures days apart), so that is what "id" reports.
        char node_src[UCLEAN1_NODE_LEN * 2 + 1];
        char node_dst[UCLEAN1_NODE_LEN * 2 + 1];
        bytes_to_hex(node_src, payload + UCLEAN1_OFF_NODE_SRC, UCLEAN1_NODE_LEN);
        bytes_to_hex(node_dst, payload + UCLEAN1_OFF_NODE_DST, UCLEAN1_NODE_LEN);

        // ctrl bits 7-6: 01 = message, 10 = ACK, 00 = reply to a command.
        int ctrl = payload[UCLEAN1_OFF_CTRL] & 0xc0;
        if (ctrl == 0xc0) {
            decoder_log(decoder, 2, __func__, "unknown ctrl type");
            ret = DECODE_FAIL_SANITY;
            continue;
        }
        char const *role = "reply";
        if (ctrl == 0x40)
            role = "message";
        else if (ctrl == 0x80)
            role = "ack";

        // Message body: payload[10] = N, then N bytes at payload[11]. For alarm
        // frames (N >= 2) the body is [type, state]; type is one of the 5 alarm
        // groups in the file header.
        int msg_len = payload[UCLEAN1_OFF_MSGLEN];

        // Second gate: the tag is constant and payload[0] restates the length
        // as 12 + N, so a mismatch means a CRC-valid but misaligned/misparsed
        // frame. Also bounds N so that the body and the application CRC fit
        // inside the payload.
        if (payload[UCLEAN1_OFF_TAG] != 0xcc || payload[UCLEAN1_OFF_TAG + 1] != 0x6e) {
            decoder_log(decoder, 2, __func__, "tag mismatch");
            ret = DECODE_FAIL_SANITY;
            continue;
        }
        if (payload[0] != 12 + msg_len || UCLEAN1_OFF_MSGTYPE + msg_len + UCLEAN1_APP_CRC_LEN > UCLEAN1_PAYLOAD_LEN) {
            decoder_log(decoder, 2, __func__, "msg_len inconsistent with header");
            ret = DECODE_FAIL_SANITY;
            continue;
        }

        // Third gate: the application-layer CRC-16/CCITT-FALSE the unit appends
        // right after the body, covering payload[2] .. payload[10+N].
        unsigned app_crc_pos  = UCLEAN1_OFF_MSGTYPE + msg_len;
        uint16_t app_crc_calc = crc16(&payload[UCLEAN1_OFF_CRC_FROM],
                app_crc_pos - UCLEAN1_OFF_CRC_FROM, 0x1021, 0xffff);
        uint16_t app_crc_recv = (payload[app_crc_pos] << 8) | payload[app_crc_pos + 1];
        if (app_crc_calc != app_crc_recv) {
            decoder_log(decoder, 2, __func__, "application CRC-16 mismatch");
            ret = DECODE_FAIL_MIC;
            continue;
        }

        // Log the message part only: whatever follows the application CRC is
        // the stale TX buffer, which differs from frame to frame.
        unsigned payload_len = app_crc_pos + UCLEAN1_APP_CRC_LEN;
        decoder_log_bitrow(decoder, 2, __func__, payload, payload_len * 8, "payload");

        uint8_t const *body = &payload[UCLEAN1_OFF_MSGTYPE];
        int msg_type        = body[0];                       // valid when msg_len >= 1
        int msg_state       = payload[UCLEAN1_OFF_MSGSTATE]; // valid when msg_len >= 2
        int is_reply        = ctrl == 0x00;
        int is_alarm        = !is_reply && msg_len == 2 && msg_type >= 0x20 && msg_type <= 0x26 && msg_type != 0x24;
        // The heartbeat is a 1-byte body, alarms are [type, state], commands
        // are [cmd, params...] and replies [reply type, data...].
        char const *msg_name = "?";
        if (is_reply)
            msg_name = msg_type == 0x42   ? "status"
                       : msg_type == 0x43 ? "inputs"
                       : msg_type == 0x44 ? "outputs"
                       : msg_type == 0x45 ? "batches"
                       : msg_type == 0x46 ? "sludge"
                                          : "?";
        else if (msg_len == 1 && msg_type == 0x24)
            msg_name = "heartbeat";
        else if (is_alarm)
            msg_name = msg_type == 0x20   ? "chemical_low"
                       : msg_type == 0x21 ? "high_water"
                       : msg_type == 0x22 ? "device_fault"
                       : msg_type == 0x23 ? "sludge_reminder"
                                          : "gsm_fault";
        else if (msg_len >= 1 && msg_type < 0x20)
            msg_name = msg_type == 0x03   ? "get_status"
                       : msg_type == 0x07 ? "get_inputs"
                       : msg_type == 0x08 ? "get_outputs"
                       : msg_type == 0x0c ? "get_batches"
                       : msg_type == 0x0f ? "get_sludge"
                                          : "command";

        // Reply data after the type byte, as hex; plus the confirmed counters.
        char msg_data[2 * UCLEAN1_PAYLOAD_LEN + 1] = {0};
        if (is_reply && msg_len > 1)
            bytes_to_hex(msg_data, body + 1, msg_len - 1);
        int has_batches = is_reply && msg_type == 0x45 && msg_len >= 5;
        int has_sludge  = is_reply && msg_type == 0x46 && msg_len >= 5;
        int word1       = (body[1] << 8) | body[2];
        int word2       = (body[3] << 8) | body[4];

        /* clang-format off */
        data_t *data = data_make(
                "model",     "",           DATA_STRING, "Uponor-Clean1",
                "id",        "Node ID",    DATA_STRING, node_src,
                "role",      "Role",       DATA_STRING, role,
                "node_dst",  "Node dst",   DATA_STRING, node_dst,
                "msg_len",   "Msg length", DATA_INT,    msg_len,
                "msg_type",  "Msg type",   DATA_COND, msg_len >= 1, DATA_FORMAT, "0x%02x", DATA_INT, msg_type,
                "msg_name",  "Msg name",   DATA_COND, msg_len >= 1, DATA_STRING, msg_name,
                "msg_state", "Msg state",  DATA_COND, is_alarm, DATA_INT,    msg_state,
                "msg_data",  "Msg data",   DATA_COND, is_reply && msg_len > 1, DATA_STRING, msg_data,
                "batch_count", "Batch counter", DATA_COND, has_batches, DATA_INT, word1,
                "batch_e021",  "Batches with E021", DATA_COND, has_batches, DATA_INT, word2,
                "sludge_count", "Sludge counter", DATA_COND, has_sludge, DATA_INT, word1,
                "sludge_limit", "Sludge limit", DATA_COND, has_sludge, DATA_INT, word2,
                "mic",       "Integrity",  DATA_STRING, "CRC",
                NULL);
        /* clang-format on */
        decoder_output_data(decoder, data);
        events++;
    }

    // A single exchange can land as two rows (message + ACK) in one buffer;
    // decode every one rather than stopping at the first.
    return events ? events : ret;
}

static char const *const uponor_clean1_output_fields[] = {
        "model",
        "id",
        "role",
        "node_dst",
        "msg_len",
        "msg_type",
        "msg_name",
        "msg_state",
        "msg_data",
        "batch_count",
        "batch_e021",
        "sludge_count",
        "sludge_limit",
        "mic",
        NULL,
};

// reset_limit ends the packet after a gap with no transition; Manchester
// guarantees a transition at least every 2 half-bits, so ~100 us is safe and
// still splits the two packets of an exchange (~19 ms apart) into separate rows.
r_device const uponor_clean1 = {
        .name        = "Uponor Clean 1 wastewater unit (-f 868.05M -s 1000k)",
        .modulation  = FSK_PULSE_MANCHESTER_ZEROBIT,
        .short_width = UCLEAN1_BIT_US,
        .long_width  = UCLEAN1_BIT_US,
        .reset_limit = 100,
        .decode_fn   = &uponor_clean1_decode,
        .fields      = uponor_clean1_output_fields,
};
