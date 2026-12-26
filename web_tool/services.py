"""Typed in-process endpoints. Each aiohttp app owns an isolated Yomk server.

Use the public instance API so tests and embedded apps can close independently. The
process-wide builder cannot be initialized again after shutdown. Business callbacks
keep their existing locks; Yomk requests do not serialize hardware operations.
"""

from dataclasses import dataclass

from yomk.msgs import YomkMsg, unpack
from yomk.msgs.server import Response, ResStatus
from yomk.server import YomkServer, YomkService


@dataclass
class Command(YomkMsg):
    kind: str
    connection: str
    body: object


@dataclass
class Snapshot(YomkMsg):
    connection: str = ""


class ConsoleService(YomkService):
    def __init__(self, owner, name, command, snapshot):
        super().__init__(owner)
        self.set_name(name)
        self._command = command
        self._snapshot = snapshot

    def init(self):
        if self._command is not None:
            self.install_func("/command", self.command, Command.TYPE_NAME,
                              "Execute a validated operator command")
        if self._snapshot is not None:
            self.install_func("/snapshot", self.snapshot, Snapshot.TYPE_NAME,
                              "Read current state without acquiring control")
        return 0

    def command(self, message):
        value = unpack(message, Command)
        if not value:
            return Response(ResStatus.Invalid, value.error)
        command = value.msg
        return Response(ResStatus.Succeeded, data=self._command(
            command.kind, command.connection, command.body))

    def snapshot(self, message):
        value = unpack(message, Snapshot)
        if not value:
            return Response(ResStatus.Invalid, value.error)
        return Response(ResStatus.Succeeded, data=self._snapshot(value.msg.connection))

    def deinit(self):
        self._command = self._snapshot = None


class Endpoint:
    def __init__(self, runtime, name):
        self.runtime, self.name = runtime, name

    def _request(self, operation, message):
        owner = self.runtime.owner
        if owner is None:
            raise RuntimeError("console runtime is not running")
        response = owner.request(self.name + operation, message)
        if response.status != ResStatus.Succeeded:
            raise RuntimeError(response.msg)
        return response.data

    def command(self, kind, connection, body):
        return self._request("/command", Command(kind, connection, body))

    def snapshot(self, connection=""):
        return self._request("/snapshot", Snapshot(connection))


class ConsoleRuntime:
    def __init__(self):
        self.owner = None
        self._bindings = {}

    def bind(self, name, command=None, snapshot=None):
        if self.owner is not None or name in self._bindings:
            raise ValueError(f"duplicate or late service registration: {name}")
        self._bindings[name] = (command, snapshot)
        return Endpoint(self, name)

    async def lifecycle(self, app):
        self.owner = YomkServer.create(async_thread_count=2)
        try:
            self.owner.start_service(["/YomkServerInfo"])
            for name, (command, snapshot) in self._bindings.items():
                if self.owner.add_service(ConsoleService(self.owner, name, command, snapshot)) != 0:
                    raise RuntimeError(f"cannot initialize console service: {name}")
            yield
        finally:
            for name in reversed(self.owner.service_names()):
                self.owner.del_service(name)
            self.owner.shutdown()
            self.owner = None


# String keys keep compatibility with Ubuntu 22.04 aiohttp 3.8.
RUNTIME = "console_runtime"


def bind(app, name, *, command=None, snapshot=None):
    if RUNTIME not in app:
        runtime = app[RUNTIME] = ConsoleRuntime()
        # First cleanup context exits last, after page workers and sockets have closed.
        app.cleanup_ctx.insert(0, runtime.lifecycle)
    return app[RUNTIME].bind(name, command, snapshot)
