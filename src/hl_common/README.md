# hl_common

The start and the stop that all long-running Python nodes share.

**Status:** P2. Ten nodes use it.

```python
from hl_common.node_main import run

run(MyNode)                 # one thread
run(MyNode, threads=4)      # callbacks in parallel
```

## A node ends within 3 s, even if the middleware blocks

After SIGINT, a node finishes its current callback and deletes itself. Fast DDS, the middleware below ROS 2, sometimes blocked forever in that last step ([cause](../../docs/errors_challenges_along_the_way.md#p2-a-python-node-ignored-the-stop-signals)). `ros2 launch` then had to kill the node, and the trial counted as failed.

`run()` therefore sets a 3 s limit for the teardown. The timer belongs to the C library, because the blocked call also stops Python. A node that reaches the limit first logs where it was blocked.

| End | Exit code |
|---|---:|
| SIGINT or SIGTERM, also with a blocked teardown | 0 |
| error in a callback | 1 |

## Tests

`test/test_node_main.py` ends a small node in all these ways, with one and with four threads.
