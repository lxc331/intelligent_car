"""按车关机：先停车端程序，再执行系统关机，避免直接断电。

流程与桌面端 ``carapp.core.vehicle_power`` 保持一致：
1. 停止 start_node 服务与 ClawPi 容器；
2. sync 后执行 ``shutdown -h now``；
3. 界面提示等待指示灯熄灭后再断开电源。

只操作调用方指定的 ``host``；连接可注入，便于离线验证。
"""

from __future__ import annotations

# 每步都带 || true：关机前任何一步失败都不该拦住后续的 sync/shutdown。
STEPS = (
    "sudo -n systemctl stop start_node.service 2>/dev/null || true",
    "sudo -n docker stop ClawPi 2>/dev/null || true",
    "sudo -n sync",
    "sudo -n shutdown -h now",
)


class SshRunner:
    """一条 SSH 连接上顺序执行命令；关机命令会让连接自己断开。"""

    def __init__(self, client):
        self.client = client

    def run(self, command, disconnect=False):
        _stdin, stdout, stderr = self.client.exec_command(command, timeout=30)
        if disconnect:
            # shutdown 会立即切断会话，拿不到退出码是正常情况。
            return None, ""
        status = stdout.channel.recv_exit_status()
        text = (stderr.read() or stdout.read()).decode("utf-8", "replace").strip()
        return status, text

    def close(self):
        self.client.close()


def ssh_connect(host, username, password, port=22):
    import paramiko

    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        host,
        port=int(port or 22),
        username=username,
        password=password,
        timeout=8,
        banner_timeout=8,
        auth_timeout=8,
    )
    return SshRunner(client)


class VehiclePower:
    """把「关闭某一台车」收在一个地方；不依赖界面，也不依赖车辆注册表。"""

    def __init__(self, connect=None, log=None):
        self._connect = connect or ssh_connect
        self.log = log or (lambda text: None)

    def shutdown(self, host, username="pi", password="", port=22):
        """返回 ``(ok, detail)``；detail 直接给界面/日志用。"""
        host = str(host or "").strip()
        if not host:
            return False, "没有车辆地址"
        try:
            runner = self._connect(host, username, password, port)
        except Exception as exc:
            return False, "无法连接 %s：%s" % (host, exc)
        try:
            for index, command in enumerate(STEPS[:-1], 1):
                try:
                    status, text = runner.run(command)
                except Exception as exc:
                    return False, "第 %d 步失败：%s" % (index, exc)
                if status not in (0, None):
                    return False, "第 %d 步返回 %s：%s" % (
                        index,
                        status,
                        text[:120] or "未知错误",
                    )
                self.log("关机准备 %d/%d 完成" % (index, len(STEPS) - 1))
            try:
                runner.run(STEPS[-1], disconnect=True)
            except Exception as exc:
                # shutdown 主动断开会话，这里通常就是成功。
                self.log("关机指令下发后连接断开：%s" % exc)
            return True, "已下发关机指令"
        finally:
            try:
                runner.close()
            except Exception:
                pass
