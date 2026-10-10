"""Golden wire bytes for the site payloads.

The UE client decodes these exact bytes in
`VirtualPlanet/ARApp/Source/ARApp/Tests/SitePayloadTests.cpp`; change both
together, and bump `PAYLOAD_VERSION` on any layout change.
"""

from engine.utils.serialization import Serialization

from pcg.payloads import PAYLOAD_VERSION, ServiceNpcPayload, SitePayload

SERVICE_NPC_HEX = (
    "01000000"
    "12000000307830303030303030306465616462656566"
    "12000000307830313233343536373839616263646566"
    "040000006d617274"
    "0400000073686f70"
    "040000004d696b61"
    "0f0000006d696b615f73686f705f696e74726f"
    "02000000"
)

SITE_HEX = (
    "01000000"
    "12000000307830313233343536373839616263646566"
    "0c00000063756269745f63656e746572"
    "040000006865616c"
    "00000000"
    "01"
)


def test_payload_version_is_one():
    assert PAYLOAD_VERSION == 1


def test_service_npc_payload_bytes():
    payload = ServiceNpcPayload(
        payload_version=1,
        actor_key="0x00000000deadbeef",
        site_key="0x0123456789abcdef",
        kind="mart",
        service="shop",
        name="Mika",
        dialogue_id="mika_shop_intro",
        shop_item_count=2,
    )
    assert Serialization.serialize(payload).hex() == SERVICE_NPC_HEX


def test_site_payload_bytes():
    payload = SitePayload(
        payload_version=1,
        site_key="0x0123456789abcdef",
        kind="cubit_center",
        service="heal",
        source_id="",
        synthetic=1,
    )
    assert Serialization.serialize(payload).hex() == SITE_HEX
