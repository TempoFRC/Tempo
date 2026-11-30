"""cached authored endpoints and the frame shared by mixed-origin Setlists."""

from .alliance import Alliance

revision = 0


def changed():
    global revision
    revision += 1


class Cached:
    __slots__ = ("config", "pack", "alliance", "revision", "start", "end")

    def __init__(self, config, pack, alliance, version, start, end):
        self.config = config
        self.pack = pack
        self.alliance = alliance
        self.revision = version
        self.start = start
        self.end = end

    def matches(self, config, pack, alliance, version):
        return (self.config is config and self.pack is pack and self.alliance is alliance
                and self.revision == version)


class AuthoredAllianceFrame:
    def __init__(self):
        self.first = None
        self.blue = False
        self.red = False

    def add_path(self, origin):
        if self.first is None:
            self.first = origin
        self.blue |= origin is Alliance.BLUE
        self.red |= origin is Alliance.RED

    def fallback(self):
        return self.first if self.blue and self.red else None
