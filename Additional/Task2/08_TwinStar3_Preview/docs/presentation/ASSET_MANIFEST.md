# 图形与数据来源

- 场地外墙、内墙和两车原始起点取自 Task02_CBS/Evidence/SIM/Star2/parallel-01/input.json，SHA-256 为 b1bd657d54484649ba4e185397e53646b535ce298cfbc89109abf296a1bca2a4。终点为对方起点。111 对应 B，116 对应 A。
- 协调动作参考 Evidence/Lab8 下 gazebo-concurrent-normal-1796830726 与 gazebo-concurrent-delayed-1796830931 的 inputs/schedule.json 和 execution.log。仅借用先停、让行、清出再放行的次序。交汇点、等待点、转折段和时间是新编的示意数据。车标和光圈不代表机器人尺寸、定位精度或安全包络。
- src/presentation/graphics 里的 build.py 读取原图数据和模板生成单文件 TwinStar3.html。图标、路线和图表用内嵌 SVG 绘制。部署不需要外部资源、字体或运行时依赖。
- 构建环境为 Windows Python 3.14.0。浏览器核验使用 Node 24.11.1 和已有 playwright-core 1.66.0-alpha-2026-12-10，仅供测试。
