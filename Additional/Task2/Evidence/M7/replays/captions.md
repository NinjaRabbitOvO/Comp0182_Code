# M7.2 多机器人规划回放 · Multi-robot planning replays

原始数据见 [02_scalability_results.json](../02_scalability_results.json)。每组 10 次求解的逐机路径完全一致，每个回放使用该组第 1 次求解。动画按逻辑步在格心之间线性插值，播放时长仅供展示。到达目标后的停驻不计入等待次数。

Each replay uses the first of ten runs with identical per-robot paths. The animation interpolates linearly between cell centres at successive logical steps. Playback speed is illustrative. Wait counts exclude time parked after arrival.

## 2 台机器人 · 2 robots

[中文回放](m7-02-robots-zh.gif)　图 M7.2（2 台）　2 台机器人在 9×9 开放网格上的 CBS 规划轨迹（T001）。到第 10 步时全部机器人均已到达目标，合计 18 次移动、0 次等待。规划最小中心距为 0.500 m。两台机器人均无需等待。

[English replay](m7-02-robots-en.gif)　Figure M7.2 (2 robots). CBS paths for 2 robots on an open 9 × 9 grid (T001). All robots reach their goals by step 10, with 18 moves and 0 waits in total. Minimum planned centre separation is 0.500 m. Neither robot waits.

实验编号 / Run IDs　T001, T008, T015, T022, T029, T036, T043, T050, T057, T064

## 3 台机器人 · 3 robots

[中文回放](m7-03-robots-zh.gif)　图 M7.2（3 台）　3 台机器人在 9×9 开放网格上的 CBS 规划轨迹（T002）。到第 10 步时全部机器人均已到达目标，合计 26 次移动、2 次等待。规划最小中心距为 0.500 m。C 在 (4, 3) 等待第 4、5 步。

[English replay](m7-03-robots-en.gif)　Figure M7.2 (3 robots). CBS paths for 3 robots on an open 9 × 9 grid (T002). All robots reach their goals by step 10, with 26 moves and 2 waits in total. Minimum planned centre separation is 0.500 m. C waits at (4, 3) on steps 4, 5.

实验编号 / Run IDs　T002, T009, T016, T023, T030, T037, T044, T051, T058, T065

## 4 台机器人 · 4 robots

[中文回放](m7-04-robots-zh.gif)　图 M7.2（4 台）　4 台机器人在 9×9 开放网格上的 CBS 规划轨迹（T003）。到第 10 步时全部机器人均已到达目标，合计 36 次移动、2 次等待。规划最小中心距为 0.500 m。C 在 (4, 3) 等待第 4、5 步。

[English replay](m7-04-robots-en.gif)　Figure M7.2 (4 robots). CBS paths for 4 robots on an open 9 × 9 grid (T003). All robots reach their goals by step 10, with 36 moves and 2 waits in total. Minimum planned centre separation is 0.500 m. C waits at (4, 3) on steps 4, 5.

实验编号 / Run IDs　T003, T010, T017, T024, T031, T038, T045, T052, T059, T066

## 5 台机器人 · 5 robots

[中文回放](m7-05-robots-zh.gif)　图 M7.2（5 台）　5 台机器人在 9×9 开放网格上的 CBS 规划轨迹（T004）。到第 16 步时全部机器人均已到达目标，合计 52 次移动、2 次等待。规划最小中心距为 0.500 m。C 在 (4, 3) 等待第 4、5 步。

[English replay](m7-05-robots-en.gif)　Figure M7.2 (5 robots). CBS paths for 5 robots on an open 9 × 9 grid (T004). All robots reach their goals by step 16, with 52 moves and 2 waits in total. Minimum planned centre separation is 0.500 m. C waits at (4, 3) on steps 4, 5.

实验编号 / Run IDs　T004, T011, T018, T025, T032, T039, T046, T053, T060, T067

## 6 台机器人 · 6 robots

[中文回放](m7-06-robots-zh.gif)　图 M7.2（6 台）　6 台机器人在 9×9 开放网格上的 CBS 规划轨迹（T005）。到第 16 步时全部机器人均已到达目标，合计 68 次移动、2 次等待。规划最小中心距为 0.500 m。C 在 (4, 3) 等待第 4、5 步。

[English replay](m7-06-robots-en.gif)　Figure M7.2 (6 robots). CBS paths for 6 robots on an open 9 × 9 grid (T005). All robots reach their goals by step 16, with 68 moves and 2 waits in total. Minimum planned centre separation is 0.500 m. C waits at (4, 3) on steps 4, 5.

实验编号 / Run IDs　T005, T012, T019, T026, T033, T040, T047, T054, T061, T068

## 7 台机器人 · 7 robots

[中文回放](m7-07-robots-zh.gif)　图 M7.2（7 台）　7 台机器人在 9×9 开放网格上的 CBS 规划轨迹（T006）。到第 16 步时全部机器人均已到达目标，合计 84 次移动、2 次等待。规划最小中心距为 0.500 m。C 在 (4, 3) 等待第 4、5 步。

[English replay](m7-07-robots-en.gif)　Figure M7.2 (7 robots). CBS paths for 7 robots on an open 9 × 9 grid (T006). All robots reach their goals by step 16, with 84 moves and 2 waits in total. Minimum planned centre separation is 0.500 m. C waits at (4, 3) on steps 4, 5.

实验编号 / Run IDs　T006, T013, T020, T027, T034, T041, T048, T055, T062, T069

## 8 台机器人 · 8 robots

[中文回放](m7-08-robots-zh.gif)　图 M7.2（8 台）　8 台机器人在 9×9 开放网格上的 CBS 规划轨迹（T007）。到第 16 步时全部机器人均已到达目标，合计 100 次移动、2 次等待。规划最小中心距为 0.500 m。C 在 (4, 3) 等待第 4、5 步。

[English replay](m7-08-robots-en.gif)　Figure M7.2 (8 robots). CBS paths for 8 robots on an open 9 × 9 grid (T007). All robots reach their goals by step 16, with 100 moves and 2 waits in total. Minimum planned centre separation is 0.500 m. C waits at (4, 3) on steps 4, 5.

实验编号 / Run IDs　T007, T014, T021, T028, T035, T042, T049, T056, T063, T070
