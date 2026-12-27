"""Public node1 entry point for the verified home configuration."""
from config.launch import home_only

def main():
    home_only()
    from node1.ui.touch_ui import main as launch
    launch()

if __name__ == '__main__':
    main()
