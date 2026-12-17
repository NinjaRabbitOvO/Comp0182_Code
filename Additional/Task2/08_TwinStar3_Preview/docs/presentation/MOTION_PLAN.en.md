# Animation timing
- One presentation clock drives map, heading, trajectory, stage, timer and charts. Travel has short acceleration and braking phases with stops to turn at bends. Pose noise and physical dynamics are omitted.
- Reach W at 11.5 s and C at 13.5 s. With dwell d seconds, release at 18 + d seconds. Scenario changes restart playback. Stage jumps pause at the selected frame.
- Reduced motion starts with a still view and allows stage selection. Pause when hidden or outside the viewport. Cancel frames and listeners on close. Without scripts show a static route and text.
- Check fixed progress at 0, 25%, 50%, 75%, 100% and key handovers. Measure active frame intervals separately for 10 seconds.
