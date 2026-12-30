"""Cooperative refresh signals; only the estimator owns optimization state."""

from threading import Event


class EstimationRefresh:
    """Bound interruption chains so a stream of frames cannot prevent completion.

    Requests carry no observations/state. Scheduler publication remains the only
    source of new data. Checks run only at completed optimizer iterations.
    """

    def __init__(self, *, min_iterations=2, max_interruptions=2):
        if (
            isinstance(min_iterations, bool)
            or not isinstance(min_iterations, int)
            or min_iterations < 1
            or isinstance(max_interruptions, bool)
            or not isinstance(max_interruptions, int)
            or max_interruptions < 0
        ):
            raise ValueError('positive min_iterations and nonnegative max_interruptions required')
        self.min_iterations = min_iterations
        self.max_interruptions = max_interruptions
        self._new_data = Event()
        self._chain = 0
        self._interrupted = None

    def start(self):
        self._new_data.clear()
        self._interrupted = None

    def request(self):
        self._new_data.set()

    def should_interrupt(self, iterations):
        return (
            iterations >= self.min_iterations
            and self._new_data.is_set()
            and self._chain < self.max_interruptions
        )

    def interrupted(self, exc):
        self._interrupted = dict(exc.evaluations)

    def finish(self, result):
        detail = self._interrupted
        if detail is not None:
            self._chain += 1
        else:
            # A completed non-interrupted attempt breaks restart starvation,
            # whether it succeeds, rejects the fit, or establishes a hold.
            self._chain = 0
        return dict(
            interrupted=detail is not None,
            consecutive_interruptions=self._chain,
            interrupted_evaluations=detail,
        )
