# -*- coding: utf-8 -*-
"""测试包：先把配置写盘重定向到临时目录，再加载任何测试模块。

2026-11-28 事故：某个用 ``DEFAULTS + 假地址`` 构造的测试配置被写进了真实的
``app/config/settings.json``，覆盖了实车追踪标定（4 条）与巡航调参。根因是
``save_config`` 的默认路径在函数定义时就绑定了真实文件。

现在 ``load_config`` / ``save_config`` 在调用时解析 ``carapp.config.CONFIG_PATH``，
这里把它指向每个测试进程独立的临时目录。需要操作真实配置的测试必须显式传
``path``；确实要关闭隔离时设环境变量 ``CARAPP_ALLOW_REAL_CONFIG=1``。
"""
import os
import tempfile

import carapp.config as _config

if not os.environ.get("CARAPP_ALLOW_REAL_CONFIG"):
    _config.CONFIG_PATH = os.path.join(
        tempfile.mkdtemp(prefix="carapp-test-"), "settings.json")
