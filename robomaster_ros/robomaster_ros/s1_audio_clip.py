"""Clip-based host-to-S1 speaker playback for the constrained S1 backends.

A non-rooted S1 accepts host audio only through the app-compatible
"speak through the robot" stream: an Opus clip transfer (0x5F START,
length-prefixed packets in 960-byte blocks, 0x5F STOP with md5) followed
by a PLAY command (0xB3). The stock app splits long audio into 4.8 s clips
and issues one PLAY per clip; transfers outpace playback, so every PLAY
preempts the previous clip and only the tail stays audible. This module
sends the whole utterance as a single clip — the protocol caps a clip at
64 KiB of Opus, about 52 s of speech — followed by exactly one PLAY.

Verified on hardware on 2026-08-12, including playback while driving in a
LAB session. Kept free of ROS and SDK imports so it can be unit-tested
standalone; the caller provides any object exposing ``send_duss`` and
``send_audio_block`` (the LAB facade's ``robot.base``, or a SOLO robot).
"""
import hashlib
import time
from pathlib import Path

MIC_CHANNELS = 1
MIC_SAMPLE_WIDTH_BYTES = 2
MIC_AUDIO_CHUNK_BYTES = 960
TX_SAMPLE_RATE = 12000
OPUS_FRAME_SAMPLES = 240
OPUS_FRAME_BYTES = OPUS_FRAME_SAMPLES * MIC_CHANNELS * MIC_SAMPLE_WIDTH_BYTES
OPUS_BIT_RATE = 10000
AUDIO_TRANSFER_ID = bytes.fromhex("00000100")
AUDIO_PACKET_INTERVAL_SECONDS = 0.006
AUDIO_START_DELAY_SECONDS = 0.055
AUDIO_STOP_DELAY_SECONDS = 0.055
AUDIO_PLAY_DELAY_SECONDS = 0.107
AUDIO_PLAY_PAYLOAD = bytes.fromhex("0b040000010001000001")
MAX_CLIP_BYTES = 0xFFFF


def build_audio_start_payload(packet_count: int, total_bytes: int) -> bytes:
    if not 1 <= packet_count <= 0xFFFF:
        raise ValueError("packet_count must be between 1 and 65535")
    if not 1 <= total_bytes <= 0xFFFF:
        raise ValueError("total_bytes must be between 1 and 65535")
    return (
        b"\x00"
        + AUDIO_TRANSFER_ID
        + int(packet_count).to_bytes(2, "little")
        + int(total_bytes).to_bytes(2, "little")
        + b"\x00" * 8
    )


def build_audio_stop_payload(encoded: bytes) -> bytes:
    return b"\x02" + hashlib.md5(encoded).digest()


def pcm_from_audio_file(filename: str) -> bytes:
    """Decode any audio file to 12 kHz mono s16 PCM."""
    import av

    path = Path(filename).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(path)
    with av.open(str(path)) as container:
        if not container.streams.audio:
            raise ValueError(f"No audio stream found in {path}")
        resampler = av.AudioResampler(
            format="s16", layout="mono", rate=TX_SAMPLE_RATE)
        pending = bytearray()
        for frame in container.decode(audio=0):
            converted = resampler.resample(frame)
            frames = (
                converted
                if isinstance(converted, (list, tuple))
                else (converted,)
            )
            for output in frames:
                if output is None or not output.planes:
                    continue
                byte_count = (
                    int(output.samples)
                    * MIC_CHANNELS
                    * MIC_SAMPLE_WIDTH_BYTES
                )
                pending.extend(bytes(output.planes[0])[:byte_count])
    return bytes(pending)


def encode_audio_file_to_clip(filename: str) -> "tuple[bytes, float]":
    """Encode an audio file to (length-prefixed Opus stream, duration in s).

    Uses the stable "libopus" encoder — av's built-in "opus" encoder is
    marked experimental and refuses to open.
    """
    import av

    pcm = pcm_from_audio_file(filename)
    seconds = len(pcm) / (TX_SAMPLE_RATE * MIC_SAMPLE_WIDTH_BYTES)

    pending = bytearray(pcm)
    remainder = len(pending) % OPUS_FRAME_BYTES
    if remainder:
        pending.extend(b"\x00" * (OPUS_FRAME_BYTES - remainder))
    codec = av.CodecContext.create("libopus", "w")
    codec.sample_rate = TX_SAMPLE_RATE
    codec.layout = "mono"
    codec.format = "s16"
    codec.bit_rate = OPUS_BIT_RATE
    codec.options = {"application": "voip", "frame_duration": "20", "vbr": "on"}
    encoded = bytearray()

    def _emit(packets) -> None:
        for packet in packets:
            payload = bytes(packet)
            encoded.extend(len(payload).to_bytes(2, "little"))
            encoded.extend(payload)

    for offset in range(0, len(pending), OPUS_FRAME_BYTES):
        frame = av.AudioFrame(
            format="s16", layout="mono", samples=OPUS_FRAME_SAMPLES)
        frame.sample_rate = TX_SAMPLE_RATE
        frame.planes[0].update(pending[offset:offset + OPUS_FRAME_BYTES])
        _emit(codec.encode(frame))
    _emit(codec.encode(None))
    return bytes(encoded), seconds


def play_cached_clip(base) -> None:
    """Issue PLAY for whatever clip the robot has cached.

    The robot persists the last successfully transferred clip across power
    cycles, and PLAY works in every session mode — including LAB, where new
    transfers are impossible (verified on hardware 2026-08-13). This is the
    only speaker output available while driving via the LAB backend.
    """
    base.send_duss(0x02, 0x09, 0x40, 0x3F, 0xB3, AUDIO_PLAY_PAYLOAD)


def send_clip(base, filename: str) -> float:
    """Transfer one clip and issue a single PLAY; return its duration in s.

    ``base`` is any transport exposing ``send_duss`` and ``send_audio_block``.
    Playback runs on the robot; there is no completion notification, so the
    caller should wait the returned duration. Raises ValueError when the
    encoded clip exceeds the 64 KiB protocol limit — split the text into
    sentences and send one clip each instead.
    """
    encoded, seconds = encode_audio_file_to_clip(filename)
    if len(encoded) > MAX_CLIP_BYTES:
        raise ValueError(
            f"Encoded clip is {len(encoded)} B (~{seconds:.0f} s); the "
            f"protocol caps a clip at {MAX_CLIP_BYTES} B — split the audio")
    chunks = [
        encoded[offset:offset + MIC_AUDIO_CHUNK_BYTES]
        for offset in range(0, len(encoded), MIC_AUDIO_CHUNK_BYTES)
    ]
    base.send_duss(0x02, 0x09, 0x40, 0x3F, 0x5F,
                   build_audio_start_payload(len(chunks), len(encoded)))
    time.sleep(AUDIO_START_DELAY_SECONDS)
    for index, chunk in enumerate(chunks):
        base.send_audio_block(chunk, index)
        if index + 1 < len(chunks):
            time.sleep(AUDIO_PACKET_INTERVAL_SECONDS)
    time.sleep(AUDIO_STOP_DELAY_SECONDS)
    base.send_duss(0x02, 0x09, 0x40, 0x3F, 0x5F,
                   build_audio_stop_payload(encoded))
    time.sleep(AUDIO_PLAY_DELAY_SECONDS)
    base.send_duss(0x02, 0x09, 0x40, 0x3F, 0xB3, AUDIO_PLAY_PAYLOAD)
    return seconds
