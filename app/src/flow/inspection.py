"""塔复看已经搬到 flow/observe.py（doc 55 流2）；这里只留名字，新的东西不要再加进这个文件。

flow/steps.py 的 look 步骤仍从 `.inspection` 取 `inspect_tower`；流4 换接口时直接改到 `flow.observe`。
"""
from .observe import inspect_tower, verify_tower  # noqa: F401
