---
date created: 2026-11-29  00：03
date modified: 2026-11-29  00：03
---
这个用于搜寻阶段确定最好的抓物体。以前试过很多方法，不赘述了，放弃二级评分了。
这里开始记录的v1是改了很多次的。

现在主要是看第一层物块，有比较合适的就直接去抓

算法见：[搜寻代码 GoTo](../../../src/action_pkg/action_pkg/grab/go_to.py)

离线俯视可视化演示（无需起服务或端口，直接在文件夹里双击用浏览器打开）：
- [v1/unobstructed_frontier.html](v1/unobstructed_frontier.html)