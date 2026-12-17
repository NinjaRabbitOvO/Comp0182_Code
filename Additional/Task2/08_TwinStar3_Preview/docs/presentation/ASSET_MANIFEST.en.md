# Graphics and data sources

- Outer and inner walls and both original starts come from Task02_CBS/Evidence/SIM/Star2/parallel-01/input.json, SHA-256 b1bd657d54484649ba4e185397e53646b535ce298cfbc89109abf296a1bca2a4. Goals are opposite starts. 111 is B and 116 is A.
- Coordination draws on inputs/schedule.json and execution.log in gazebo-concurrent-normal-1796830726 and gazebo-concurrent-delayed-1796830931 under Evidence/Lab8. Only the sequence of stopping, yielding, clearing and releasing is reused. Crossing, waiting point, turns and timing are newly constructed illustrations. Icons and halos convey no physical dimensions, localisation precision or safety envelope.
- build.py in src/presentation/graphics reads the original map data and template to generate a single TwinStar3.html. Embedded SVG draws icons, routes and charts. Deployment needs no external assets, fonts or runtime dependencies.
- Built on Windows with Python 3.14.0. Browser checks used Node 24.11.1 and existing playwright-core 1.66.0-alpha-2026-12-10 for testing only.
