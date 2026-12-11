from types import SimpleNamespace

PARAM_SERVICES = ("describe_parameters", "get_parameter_types", "get_parameters", "list_parameters", "set_parameters", "set_parameters_atomically")


class _Logger:
    def __init__(self):
        self.lines = []

    def info(self, m):
        self.lines.append(("info", m))

    def error(self, m):
        self.lines.append(("error", m))


class Node:
    def __init__(self, name, *, enable_rosout=True, start_parameter_services=True, **_kw):
        from . import STATE
        self._name, self._pubs, self._subs, self._srvs, self._clis = name, [], [], [], []
        self.init_kwargs = {"enable_rosout": enable_rosout, "start_parameter_services": start_parameter_services}
        self.rcl_publishers = ["/rosout"] if enable_rosout else []      # rcl 层建的，不经过 create_publisher
        self.destroyed, self._log = 0, _Logger()
        # Humble：无条件创建参数事件发布者，并在声明 use_sim_time 时用它发一条
        self._parameter_event_publisher = self.create_publisher(object, "/parameter_events", 10)
        self._parameter_event_publisher.publish(object())
        if start_parameter_services:
            for s in PARAM_SERVICES:
                self.create_service(object, f"/{name}/{s}", None)
        STATE.nodes.append(self)

    def create_publisher(self, _type, topic, _qos):
        p = SimpleNamespace(topic=topic, publish=lambda *_a: None)
        self._pubs.append(p)
        return p

    def create_subscription(self, _type, topic, callback, _qos):
        s = SimpleNamespace(topic=topic, callback=callback)
        self._subs.append(s)
        return s

    def create_service(self, _type, name, _cb):
        s = SimpleNamespace(name=name)
        self._srvs.append(s)
        return s

    def create_client(self, _type, name):
        c = SimpleNamespace(name=name)
        self._clis.append(c)
        return c

    publishers = property(lambda self: iter(self._pubs))
    subscriptions = property(lambda self: iter(self._subs))
    services = property(lambda self: iter(self._srvs))
    clients = property(lambda self: iter(self._clis))

    def get_name(self):
        return self._name

    def get_namespace(self):
        return "/"

    def get_logger(self):
        return self._log

    def _graph(self, items):
        from . import STATE
        if not STATE.discovered:
            raise RuntimeError("NodeNameNonExistentError")
        return [(x, ["some/msg/Type"]) for x in items]

    def get_publisher_names_and_types_by_node(self, _n, _ns):
        from . import STATE
        return self._graph([p.topic for p in self._pubs] + self.rcl_publishers + (["/rosout"] if STATE.extra_publisher else []))

    def get_subscriber_names_and_types_by_node(self, _n, _ns):
        return self._graph([s.topic for s in self._subs])

    def get_service_names_and_types_by_node(self, _n, _ns):
        return self._graph([s.name for s in self._srvs])

    def get_client_names_and_types_by_node(self, _n, _ns):
        return self._graph([c.name for c in self._clis])

    def destroy_node(self):
        self.destroyed += 1
