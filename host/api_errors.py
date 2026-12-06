"""剧本层用到的异常 —— **故意单独放一个文件，永不热加载**。

为什么不能留在 ``api.py`` 里：``api.py`` 支持热加载（改完不用重启服务），
而 ``reload()`` 会重新执行模块顶层，异常类会被重新创建成**新的类对象**。
这时候 ``teleop`` 里的 ``except api.Stopped`` 接不住老线程抛出的旧
``Stopped``——打断就变成"出错"，而不是干净的"已停止"。

把这两个类放在一个不参与热加载的模块里，``api.py`` 用 ``from api_errors
import ...`` 引进来，reload 多少次身份都不变。
"""

from __future__ import annotations


class Stopped(Exception):
    """剧本被打断（摇杆接管 / 急停 / 网页停止）。

    剧本里**不用捕获**：跑剧本的线程会接住它，然后停车、退出。
    """


class Aborted(Exception):
    """剧本自己中止（主动放弃，比如"这个区不做了"）。

    和 Stopped 分开只是为了让网页上显示的措辞不一样：
    Stopped = 被人打断，Aborted = 脚本自己说不干了。
    """
