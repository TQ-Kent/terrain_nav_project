"""Maze layout text files: '#' = wall, '//' lines are comments."""


def read_layout(path):
    with open(path) as f:
        return [r.rstrip('\n') for r in f if not r.startswith('//') and r.strip()]
