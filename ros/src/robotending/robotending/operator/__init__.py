"""Public ROS operator interface for desktop management."""

def main():
    from .gateway import main as run
    run()
