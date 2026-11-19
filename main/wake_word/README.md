# Ok Nino wake word (fp16)

| File | Role |
|------|------|
| `ok_nino_large_v7_fp16.json` | Phrase **Ok Nino**, cutoff **0.50**, window **8**, step **10** ms |
| `ok_nino_large_v7_fp16.tflite` | FP16 microWakeWord model, embedded in the firmware |

Same model the UK demo runs. This board feeds it from the ES8311 microphone, not a USB mic.

## Pipeline

```text
ES8311 mic, 16 kHz mono
  → microWakeWord (TFLite Micro + microfrontend)
  → on "Ok Nino": open the existing voice socket (device_wake=1)
  → server greeting, then the conversation continues
```

The wake task stays quiet while a clip is playing or a voice session owns the microphone. After a session it ignores the room for 8 seconds, then listens again. `voice start` still opens a conversation by hand.

## Verify

Serial: `On-device Ok Nino wake ready`, then `Detected Ok Nino`, then `voice requested` and the usual voice-socket logs.

The cutoff and window are compiled into `nino_mww_start` (0.50, window 8, step 10 ms, 2.6 MB arena), matching the demo.
