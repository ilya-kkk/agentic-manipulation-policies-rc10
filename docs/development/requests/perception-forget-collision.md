# Запрос: semantic forget не удаляет collision

Адресат: Agent 3 и интегратор. Ветка manipulation не редактировалась.

## Зачем

Apple `forget_object` снимает объект из `PerceptionState` и подавляет повторное восприятие в том месте. Это семантика. Collision mesh, уже отданный в planning scene, от этого вызова не исчезает.

## Контракт

`SpatialPerception.forget` оставляет запись:

```text
collision[id] = {verts, faces, semantic_forgotten: true}
```

На тесте у забытого agent-объекта осталось 132 вершины, id пропал из свежего списка objects.

Agent 3 не должен удалять препятствие из `PlanningSceneSnapshot` только потому, что perception забыл id. Геометрия убирается, когда новый проход больше не видит эти точки, либо когда исполнитель явно снял attachment. До этого движение мимо оставшегося тела не разрешается молчаливым удалением obstacle.

## Совместимость

Поле `semantic_forgotten` живёт в адаптере perception. В HTTP-ответ его кладёт интегратор, если UI или Agent 3 должны его видеть. Пока запрос не принят, Agent 3 читает геометрию как раньше и не считает `forget_object` командой очистить сцену.

## Тест

Проверка удержания вершин есть в `tests/perception/test_apple.py` (`forget_collision_vertices_retained: 132`). Тест planning scene Agent 3 этим patch не запускался.
