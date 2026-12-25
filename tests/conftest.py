import sys
from collections.abc import Callable, Iterator
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))

from simnode import SimNode, build_library


@pytest.fixture(scope="session")
def library() -> Path:
    return build_library()


@pytest.fixture
def make_node(library: Path) -> Iterator[Callable[..., SimNode]]:
    nodes: list[SimNode] = []

    def make(**options: float) -> SimNode:
        nodes.append(SimNode(library, **options))
        return nodes[-1]

    yield make
    for node in nodes:
        node.close()
