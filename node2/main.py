"""Public node2 entry point for the verified home configuration."""
from config.launch import home_only

def main():
    home_only()
    from node2.motor_controller import main as launch
    launch()

if __name__ == '__main__':
    main()
