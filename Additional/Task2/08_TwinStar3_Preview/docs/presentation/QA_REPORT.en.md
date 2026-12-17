# Preview checks

Tested TwinStar3.html on 2026-12-12, SHA-256 91d4b6ab80acd4393fc5a3bb5cc0ff173451abd0f0011a2609a81554b2d57548.

Headless Edge 159.0.4402.55 on Windows loaded a local file with networking disabled. src/presentation/qa.cjs recorded [results](../../../../../../SupportFile/Task02_CBS/08_TwinStar3_Preview/output/wpe/evidence.json), [interaction trace](../../../../../../SupportFile/Task02_CBS/08_TwinStar3_Preview/output/wpe/traces/controls.zip) and [screenshots](../../../../../../SupportFile/Task02_CBS/08_TwinStar3_Preview/output/wpe/screenshots).

| Item | Observation |
|---|---|
| 0, 5, 10 s dwell | 116 stopped at 11.5 s until 18, 23 and 28 s, waiting 6.5, 11.5 and 16.5 s respectively. Icons held position across the dwell. Starts were exchanged in all three scenarios. |
| Fixed views | Saved start, finish, 25%, 50%, 75% and crossing freeze frame. C and W are 500 mm apart in the diagram. |
| Interaction | Stage jumps, backward seeking, space, arrows, Home, End, replay, reset, speed and route toggle passed. |
| Viewport | No horizontal overflow at widths of 390, 768, 1366 or 1920 pixels. |
| Fallback | Route and explanation visible without scripts. Reduced motion starts still and pauses when enabled during playback. Refresh restores the initial view. |
| Active playback | Independent 10-second sample, 1441 frame intervals, P95 about 7.1 ms within the suggested page budget. Applies to the test environment only. |

Other browsers and physical phones remain unverified. Checks cover the teaching animation only. CBS feasibility, physical footprints, controllers and real waits were outside scope.
