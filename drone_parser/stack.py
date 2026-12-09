"""Custom Stack implementation used for single-pass nested command parsing."""

from __future__ import annotations

from typing import Generic, List, TypeVar

from .exceptions import StackUnderflowError

T = TypeVar("T")


class CustomStack(Generic[T]):
    """A lightweight, explicit LIFO stack for tracking nested parser states.

    Why use an explicit stack instead of recursion?
    1. Python enforces a default recursion limit (~1,000 frames), which causes
       deeply nested flight scripts to crash with RecursionError.
    2. Encapsulating stack operations (push, pop, peek, is_empty) keeps parser
       state transitions explicit and tracks peak nesting depth cleanly.
    """

    def __init__(self) -> None:
        self._items: List[T] = []
        self._max_depth: int = 0

    def push(self, item: T) -> None:
        """Push an element onto the top of the stack."""
        self._items.append(item)
        if len(self._items) > self._max_depth:
            self._max_depth = len(self._items)

    def pop(self) -> T:
        """Remove and return the top element of the stack."""
        if self.is_empty():
            raise StackUnderflowError("Cannot pop from an empty stack.")
        return self._items.pop()

    def peek(self) -> T:
        """Return the top element without removing it."""
        if self.is_empty():
            raise StackUnderflowError("Cannot peek into an empty stack.")
        return self._items[-1]

    def is_empty(self) -> bool:
        """Return True if the stack contains no elements."""
        return len(self._items) == 0

    @property
    def size(self) -> int:
        """Current number of elements on the stack."""
        return len(self._items)

    @property
    def max_depth(self) -> int:
        """Maximum stack depth reached during its lifetime."""
        return self._max_depth

    def __len__(self) -> int:
        return len(self._items)

    def __repr__(self) -> str:
        return f"CustomStack(size={self.size}, max_depth={self.max_depth})"
