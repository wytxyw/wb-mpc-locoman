from __future__ import annotations

from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
import time

import numpy as np

from sim_mujoco.mpc_runtime import MPCPlan, WBMPCController


@dataclass
class MPCRequest:
    q: np.ndarray
    v: np.ndarray
    measurement_time: float
    measurement_wall_time: float
    request_wall_time: float


class MPCWorker:
    """Single MPC worker with a latest-state queue of length one.

    While one solve is running, newly submitted states replace the waiting
    request. This avoids solving a backlog of states that are already stale.
    """

    def __init__(self, controller: WBMPCController) -> None:
        self.controller = controller
        self.executor = ThreadPoolExecutor(
            max_workers=1,
            thread_name_prefix="wb_mpc",
        )
        self.future: Future[MPCPlan] | None = None
        self.pending: MPCRequest | None = None

        self.requests = 0
        self.submitted_solves = 0
        self.replaced_requests = 0
        self.completed_solves = 0

    def _start(self, request: MPCRequest) -> None:
        self.future = self.executor.submit(
            self.controller.solve,
            request.q,
            request.v,
            request.measurement_time,
            request.measurement_wall_time,
            request.request_wall_time,
        )
        self.submitted_solves += 1

    def submit(
        self,
        q: np.ndarray,
        v: np.ndarray,
        measurement_time: float,
        measurement_wall_time: float,
    ) -> None:
        self.requests += 1
        request = MPCRequest(
            q=q.copy(),
            v=v.copy(),
            measurement_time=measurement_time,
            measurement_wall_time=measurement_wall_time,
            request_wall_time=time.perf_counter(),
        )

        if self.future is None:
            self._start(request)
        else:
            if self.pending is not None:
                self.replaced_requests += 1
            self.pending = request

    def poll(self) -> MPCPlan | None:
        if self.future is None or not self.future.done():
            return None

        plan = self.future.result()
        self.future = None
        self.completed_solves += 1

        if self.pending is not None:
            request = self.pending
            self.pending = None
            self._start(request)

        return plan

    def close(self) -> None:
        self.pending = None
        self.executor.shutdown(wait=True)
