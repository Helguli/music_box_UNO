#! /bin/python

import sys
import mido

def convert_midi_optimized(midi_path, header_path, fallback_bpm=120):
    mid = mido.MidiFile(midi_path)
    ticks_per_beat = mid.ticks_per_beat or 480
    tempo = mido.bpm2tempo(fallback_bpm)

    raw_events = []
    for track in mid.tracks:
        abs_tick = 0
        for msg in track:
            abs_tick += msg.time
            if msg.type == 'set_tempo':
                if 150000 <= msg.tempo <= 3000000:
                    tempo = msg.tempo
                raw_events.append((abs_tick, 'tempo', tempo))
            elif msg.type == 'note_on' and msg.velocity > 0 and msg.channel != 9:
                # Fold notes into authentic music box range (MIDI 55..100)
                note = msg.note
                while note < 55:
                    note += 12
                while note > 100:
                    note -= 12
                raw_events.append((abs_tick, 'note', note))

    raw_events.sort(key=lambda x: (x[0], 0 if x[1] == 'tempo' else 1))

    # Quantize to 4ms ticks (9-bit max = 511 ticks = 2044 ms)
    packed_events = []
    last_tick = 0
    elapsed_ms = 0.0
    last_note_ms = 0.0
    first_note_seen = False

    for abs_tick, ev_type, val in raw_events:
        delta_ticks = abs_tick - last_tick
        last_tick = abs_tick
        elapsed_ms += mido.tick2second(delta_ticks, ticks_per_beat, tempo) * 1000.0

        if ev_type == 'tempo':
            tempo = val
        elif ev_type == 'note':
            if not first_note_seen:
                delta_units = 0
                first_note_seen = True
            else:
                delta_ms = elapsed_ms - last_note_ms
                delta_units = int(round(delta_ms / 4.0))
                if delta_units > 511:
                    delta_units = 511  # Cap pause at ~2.04 seconds

            last_note_ms = elapsed_ms
            # Pack: top 9 bits = delta_units (0..511), bottom 7 bits = note (0..127)
            packed = ((delta_units & 0x1FF) << 7) | (val & 0x7F)
            packed_events.append(packed)

    # End-of-song marker: 125 units (500 ms) + note 127 (0x7F)
    packed_events.append((125 << 7) | 127)

    with open(header_path, 'w') as f:
        f.write('#pragma once\n')
        f.write('#include <avr/pgmspace.h>\n\n')
        f.write(f'// {len(packed_events) - 1} notes ({len(packed_events) * 2} bytes in Flash)\n')
        f.write('const uint16_t songData[] PROGMEM = {\n  ')
        for idx, word in enumerate(packed_events):
            f.write(f'0x{word:04X}, ')
            if (idx + 1) % 12 == 0:
                f.write('\n  ')
        f.write('\n};\n')

    print(f"Optimized: {len(packed_events) - 1} notes -> {len(packed_events) * 2} bytes in {header_path}")

if __name__ == '__main__':
    if len(sys.argv) < 2:
        print("Usage: python midi2musicbox.py <input.mid> [output.h]")
        sys.exit(1)
    convert_midi_optimized(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else 'song.h')

