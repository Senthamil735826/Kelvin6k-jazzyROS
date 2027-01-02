"""Every test module plans with the brick it names in BRICK (default 'v9':
the tests written before version 10 check the 220 x 100 x 65 mm brick)."""

import pytest

from brick_arm import layout as L


@pytest.fixture(autouse=True)
def _brick(request):
    L.set_brick(getattr(request.module, 'BRICK', 'v9'))
    yield
    L.set_brick(L.DEFAULT_BRICK)
