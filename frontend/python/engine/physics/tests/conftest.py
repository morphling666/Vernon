import pytest
import vernon_dsl as vd


@pytest.fixture(scope="session", autouse=True)
def cpu_backend():
    vd.init(arch=vd.cpu)
