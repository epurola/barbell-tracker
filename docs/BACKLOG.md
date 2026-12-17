# Backlog

## Runtime & Performance Optimizations

- [ ] **Avoid 500 Hz `ActivityOutput` zero-initialization in `processingTask`** (`src/runtime/RuntimeTasks.cpp`)
  - Move `vbt::KinematicSample kinematics` and `vbt::ActivityOutput activity` outside the `while (rawImuQueue.tryPop(sample))` loop (and out of `for (;;)`) so the ~700+ byte `ActivityOutput` struct is not zero-filled 500 times/second.
  - Also avoid copying `lastCompletedRep_` / `lastCompletedJump_` into `output` on non-completing samples inside `BarbellRepAnalyzer::onSample` and `StandingJumpAnalyzer::onSample`.

- [ ] **Replace 1 ms polling in `processingTask` with FreeRTOS task notifications** (`src/runtime/RuntimeTasks.cpp`)
  - Have `acquisitionTask` (Core 1) call `xTaskNotifyGive(processingTaskHandle)` right after `rawImuQueue.tryPush(sample)`, and notify in `requestStartSession`, `requestNextSet`, `requestStopSession`, and `requestModeSelect`.
  - Replace `if (!receivedAny) vTaskDelay(pdMS_TO_TICKS(1));` with `ulTaskNotifyTake(pdTRUE, portMAX_DELAY)` so Core 0 sleeps cleanly when idle and wakes immediately when data or commands arrive.
