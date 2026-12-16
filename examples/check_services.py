"""Run against test_node.py 9 33 and the bridge with test_node.json on vcan0."""

import time

import rclpy
from cyphal_ros2_bridge.srv import Echo, RegisterBoolean, RegisterFloat32, RegisterInteger32, RegisterString


def main():
    rclpy.init()
    node = rclpy.create_node("check_bridge_services")

    def receive(client, future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        assert future.done(), client.srv_name
        return future.result()

    def call(client, request):
        return receive(client, client.call_async(request))

    echo = node.create_client(Echo, "/echo")
    registers = [
        (RegisterString, "str", ["", "пример"]),
        (RegisterInteger32, "counter", [0, -123]),
        (RegisterBoolean, "enabled", [False, True]),
        (RegisterFloat32, "gain", [0.0, -2.5]),
    ]
    clients = [node.create_client(t, "/node9/example/" + key) for t, key, _ in registers]
    for client in [echo, *clients]:
        assert client.wait_for_service(timeout_sec=5), client.srv_name

    # Cross 31 -> 0 twice for both Echo and the shared Access session.
    for i in range(65):
        assert call(echo, Echo.Request(ping=str(i))).pong == str(i), i
        index = i % len(registers)
        service, key, values = registers[index]
        value = values[(i // len(registers)) % 2]
        for write in (True, False):
            request = service.Request(write=True, value=value) if write else service.Request()
            result = call(clients[index], request)
            assert result.success and result.value == value, (i, key, write, result)
    print("Passed 65 Echo calls and 130 alternating register writes/reads")

    # The Cyphal string limit is in bytes, not Unicode characters.
    limit = "я" * 128
    assert call(echo, Echo.Request(ping=limit)).pong == limit
    assert call(echo, Echo.Request(ping=limit + "x")) == Echo.Response()

    # An outstanding Echo must not delay an independent Access request.
    ping = "__delay_70ms__"
    slow = echo.call_async(Echo.Request(ping=ping))
    time.sleep(0.010)
    result = call(clients[1], RegisterInteger32.Request())
    assert result.success and result.is_mutable and result.persistent
    assert not slow.done(), "register read blocked behind Echo"
    assert receive(echo, slow).pong == ping

    # Queue multiple requests before spinning. Each answer must reach its own caller.
    echoes = [echo.call_async(Echo.Request(ping=f"batch-{i}")) for i in range(6)]
    writes = [clients[1].call_async(RegisterInteger32.Request(write=True, value=i)) for i in range(6)]
    for i, (echo_future, write_future) in enumerate(zip(echoes, writes)):
        assert receive(echo, echo_future).pong == f"batch-{i}"
        result = receive(clients[1], write_future)
        assert result.success and result.value == i
    assert call(clients[1], RegisterInteger32.Request()).value == 5
    print("Passed delayed Echo, independent register read and 12 concurrent requests")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
