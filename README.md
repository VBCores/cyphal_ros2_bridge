# Cyphal ROS2 Bridge

Этот проект реализует мост между ROS2 и протоколом Cyphal позволяя обмениваться сообщениями и сервисами между ROS и узлами Cyphal.

## Возможности

- Поддержка обмена сообщениями между ROS2 и Cyphal.
- Трансляция сообщений и сервисов
- Гибкая настройка через JSON-конфиг.
- Использование стандартных и пользовательских типов сообщений.

## Quickstart

### 1. Установка зависимостей

Убедитесь, что у вас установлен ROS2 (*тестировали на jazzy*) и все необходимые зависимости. Добавьте этот пакет в свой ROS-workspace (не забудьте скачать сабмодули - `git clone --recurse-submodules` или после клонирования - `git submodule update --init --recursive`) и соберите пакет (`colcon build --packages-select cyphal_ros2_bridge`, `source install/setup.bash`).

Для генерации типов нужен `nnvg` (Nunavut) или `uv`. При сборке `cyphal_add_dsdl_types` читает DSDL из подмодулей `libs/types/public_regulated_data_types` и `libs/types/voltbro`. C-заголовки и C++ traits создаются в `build/cyphal_ros2_bridge/cyphal_types/{c,traits}`. В коде моста подключайте сгенерированные `.hpp`. Для Python-примера нужны отдельно сгенерированные Python-модули PyCyphal.

### 2. Конфигурация

Конфигурационный файл (JSON) определяет параметры работы моста и правила трансляции между ROS и Cyphal. Пример файла — [`examples/test_node.json`](examples/test_node.json). Там же лежит и пример cyphal-ноды ([`examples/test_node.py`](examples/test_node.py)), реализующей все сервисы и порты из этого конфига.

#### Общая структура

```json
{
    "node_id": 42,
    "interface": "<string>",
    "connections": [ {}, {} ]
}
```

- `node_id` — уникальный идентификатор узла Cyphal.
- `interface` — CAN-интерфейс (например, can0).
- `connections` — массив объектов, описывающих отдельные правила трансляции между ROS и Cyphal.

#### Описание объекта connections

Каждое подключение описывает связь между сущностями ROS и Cyphal.

**Главные поля:**

- `type` — тип сообщения/сервиса/регистра (например, Diagnostic, HMI.Led, Boolean, Float32, Angle и т.д.).
- `cyphal` — параметры для Cyphal-стороны.
- `ros` — параметры для ROS-стороны.

**Поле `cyphal`:**

- `port` — номер порта (или объект с полями read и write для bidirectional топиков).
- `node` — (опционально) ID удалённого Cyphal-узла.
- `register` — (опционально) имя регистра для работы с Cyphal Register API.

**Поле `ros`:**

- `type` — тип биндинга — `topic` или `service`.
- `direction` — направление передачи для топиков: read (Cyphal→ROS), write (ROS→Cyphal), bi (двунаправленно).
- `name` — имя ROS-топика или сервиса.

#### Примеры

Для чтения из Cyphal в ROS доступны также следующие типы.

- `Diagnostic` и `DiagnosticArray` преобразуют `uavcan.diagnostic.Record.1.1` в отдельный статус или массив с одним статусом. Для массива используется `frame_id` со значением `base_link`.
- `PowerButtons` передаёт состояние кнопок питания.
- `DriveStateSimple` поддерживает исходный 21-байтовый формат [state_simple.1.0](libs/types/legacy/DriveSimpleState.1.0.dsdl) из версии cyphal-types `0eed085`. Одноимённый тип из текущего подмодуля имеет другую структуру и несовместим с этим биндингом.

```json
{
    "type": "Diagnostic",
    "cyphal": { "port": 8184 },
    "ros": {
        "type": "topic",
        "direction": "read",
        "name": "/diagnostic"
    }
}
```

Сервис управления светодиодом на Cyphal-ноде с id 13:

```json
{
    "type": "HMI.Led",
    "cyphal": { "port": 172, "node": 13 },
    "ros": {
        "type": "service",
        "name": "/hmi/led"
    }
}
```

#### Регистры

Каждый регистр доступен как отдельный ROS-сервис. Укажите `ros.type = service`, имя регистра в `cyphal.register` и номер узла в `cyphal.node`. Поля `cyphal.port` и `ros.direction` тут не нужны. Мост использует стандартный сервис `uavcan.register.Access.1.0` на порту 384.

```json
{
    "type": "Integer32",
    "cyphal": { "register": "example.counter", "node": 9 },
    "ros": { "type": "service", "name": "/node9/example/counter" }
}
```

| `type` | ROS-сервис в `cyphal_ros2_bridge/srv` | Поле `value` |
| --- | --- | --- |
| Boolean | RegisterBoolean | bool |
| Integer32 | RegisterInteger32 | int32 |
| Float32 | RegisterFloat32 | float32 |
| String | RegisterString | string до 256 байт |

Чтение и запись используют один сервис. При чтении (`write: false` по умолчанию) поле `value` игнорируется. При записи укажите `write: true` и значение.

```bash
ros2 service call /node9/example/counter cyphal_ros2_bridge/srv/RegisterInteger32 '{}'
ros2 service call /node9/example/counter cyphal_ros2_bridge/srv/RegisterInteger32 '{write: true, value: 42}'
```

В ответе `value` содержит фактическое значение, возвращённое узлом. Флаги `is_mutable` и `persistent` показывают, можно ли менять регистр и сохраняется ли он при перезапуске. При таймауте, отсутствии регистра, несовпадении типа, массиве вместо скаляра или попытке записи в регистр только для чтения возвращается `success: false`.

#### Топики

Bidirectional топик с разными портами:

```json
{
    "type": "Angle",
    "cyphal": {
        "port": { "read": 6998, "write": 7011 },
        "node": 13
    },
    "ros": {
        "type": "topic",
        "direction": "bi",
        "name": "/node13/angle"
    }
}
```

### 3. Запуск

`ros2 run cyphal_ros2_bridge cyphal_bridge --ros-args -p "config_file:=/path/to/config.json"`

## Как добавить новый тип сообщения

1. Определите соответствие между ROS и Cyphal типами в [`src/translators/_translate_msg.hpp`](src/translators/_translate_msg.hpp).

2. Используйте макросы `MATCH_TYPE_RTC` и `MATCH_TYPE_CTR` для регистрации новых типов в [`src/translators/_ros_to_cyphal.hpp`](src/translators/_ros_to_cyphal.hpp) и [`src/translators/_cyphal_to_ros.hpp`](src/translators/_cyphal_to_ros.hpp).

---

## Асинхронные вызовы сервисов и регистров

Мост возвращает ответ ROS, когда получает результат Cyphal или истекает таймаут. Пока запрос выполняется, ROS продолжает обрабатывать топики, таймеры и другие вызовы. Таймер ROS вызывает `CyphalAsync::poll()` раз в 1 мс.

Если мост отклоняет запрос, очередь заполнена или истёк таймаут, мост пишет предупреждение и возвращает ROS-ответ со значениями полей по умолчанию. После таймаута записи проверьте фактическое значение регистра перед повторной записью.
