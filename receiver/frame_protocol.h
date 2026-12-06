// frame_protocol.h
//
// Shared between the Windows sender (MicrUs PRO capture) and the Ubuntu
// receiver (Qt display). Keep this file identical on both sides.
//
// The connection is bidirectional over one TCP socket:
//   sender   -> receiver : FRAME messages (one per NEW ultrasound scan)
//   receiver -> sender   : ACK messages (one per FRAME, sent immediately)
//                          COMMAND messages (Run/Freeze/Stop/Shutdown)
//
// All messages share the same outer framing so a stream can be parsed
// generically: read a 4-byte length prefix, then once that many bytes have
// arrived, look at the first 4 bytes of the body (the "magic") to decide which
// message type it is.
//
// All multi-byte values are little-endian (native on both x86 machines).
//
// ---------------------------------------------------------------------------
// Timing model (the Ubuntu clock is the single source of truth)
//
//   t1  VM clock,   when the sender's poll detected the new scan
//   t2  host clock, when the receiver read the bytes of that scan
//   t3  host clock, right before the receiver sent the ACK for that scan
//   t4  VM clock,   when the sender read that ACK
//
//   TCP/IP delay   delta = (t4 - t1) - (t3 - t2)   (both differences are
//                          measured on ONE clock each, so no clock sync is
//                          needed; the ACK is tiny, so delta is dominated by
//                          the scan's trip VM -> host)
//
//   delta of scan N is measured when its ACK returns (a few ms after N was
//   sent) and rides along in the header of scan N+1.
//
//   The receiver estimates the moment the probe produced a scan, on the host
//   clock, as:   t2 - delta - pollWindow/2
//   (the scan appeared somewhere inside the poll window; the middle is used).
//
// ---- FRAME message (sender -> receiver) ----
//   [4 bytes]  uint32_t totalLen    -- bytes following this field, i.e.
//                                      FRAME_HEADER_SIZE + payloadSize
//   [4 bytes]  uint32_t magic       -- FRAME_MAGIC
//   [8 bytes]  int64_t  frameNumber -- counts detected NEW scans, starts at 1.
//                                      A gap means scans were dropped.
//   [4 bytes]  int32_t  width
//   [4 bytes]  int32_t  height
//   [4 bytes]  uint32_t pixelFormat -- PIXEL_FORMAT_GRAY8 (1) or PIXEL_FORMAT_RGB888 (3);
//                                      equals the number of bytes per pixel
//   [4 bytes]  uint32_t payloadSize -- must equal width*height*pixelFormat
//   [4 bytes]  float    resXmmPerPx -- horizontal pixel size in mm/px from the SDK
//                                      (get_resolution) for THIS scan; 0 = unknown
//   [4 bytes]  float    resYmmPerPx -- vertical pixel size in mm/px (same source)
//   [4 bytes]  uint32_t pollWindowUs-- time between the previous poll and the poll that
//                                      detected this scan, microseconds
//   [4 bytes]  uint32_t dllCallUs   -- duration of the return_pixel_values() call of the poll
//                                      that detected this scan, microseconds
//   [4 bytes]  float    pollSetHz   -- poll rate that was asked for
//   [4 bytes]  float    pollAchievedHz -- poll rate actually achieved (last ~1 s)
//   [8 bytes]  int64_t  prevDeltaFrame -- scan that the next two fields belong to;
//                                      0 = no measurement available yet
//   [4 bytes]  int32_t  prevDeltaUs -- TCP/IP delay of that scan, microseconds
//   [payloadSize bytes] pixels, row-major, no row padding, exactly as delivered
//                       by the SDK (the receiver applies the orientation
//                       correction). GRAY8: 1 byte/px. RGB888: R,G,B per pixel.
//
// FRAME_HEADER_SIZE = 64 bytes (see the constant below)
//
// ---- ACK message (receiver -> sender) ----
//   [4 bytes]  uint32_t totalLen    -- bytes following this field, = ACK_HEADER_SIZE
//   [4 bytes]  uint32_t magic       -- ACK_MAGIC
//   [8 bytes]  int64_t  frameNumber -- the scan being acknowledged
//   [8 bytes]  int64_t  hostHoldUs  -- t3 - t2, host steady clock, microseconds
//
// ACK_HEADER_SIZE = 20 bytes
//
// ---- COMMAND message (receiver -> sender) ----
//   [4 bytes]  uint32_t totalLen    -- bytes following this field, = COMMAND_HEADER_SIZE
//   [4 bytes]  uint32_t magic       -- COMMAND_MAGIC
//   [1 byte]   uint8_t  commandId   -- see CommandId below
//
// COMMAND_HEADER_SIZE = magic+commandId (5 bytes)

#pragma once
#include <cstdint>

constexpr uint32_t FRAME_MAGIC = 0x55534746u;   // "USGF"
constexpr int FRAME_HEADER_SIZE =
    4 /*magic*/ + 8 /*frameNumber*/ +
    4 /*width*/ + 4 /*height*/ + 4 /*pixelFormat*/ + 4 /*payloadSize*/ +
    4 /*resXmmPerPx*/ + 4 /*resYmmPerPx*/ +
    4 /*pollWindowUs*/ + 4 /*dllCallUs*/ + 4 /*pollSetHz*/ + 4 /*pollAchievedHz*/ +
    8 /*prevDeltaFrame*/ + 4 /*prevDeltaUs*/; // = 64 bytes

constexpr uint32_t PIXEL_FORMAT_GRAY8  = 1; // 1 byte per pixel
constexpr uint32_t PIXEL_FORMAT_RGB888 = 3; // 3 bytes per pixel

constexpr uint32_t ACK_MAGIC = 0x55534741u;     // "USGA"
constexpr int ACK_HEADER_SIZE =
    4 /*magic*/ + 8 /*frameNumber*/ + 8 /*hostHoldUs*/; // = 20 bytes

constexpr uint32_t COMMAND_MAGIC = 0x55534743u; // "USGC"
constexpr int COMMAND_HEADER_SIZE = 4 /*magic*/ + 1 /*commandId*/; // = 5 bytes

enum class CommandId : uint8_t {
    Run = 1,
    Freeze = 2,
    Stop = 3,
    Shutdown = 4, // ask the sender to release the probe and exit cleanly
};
