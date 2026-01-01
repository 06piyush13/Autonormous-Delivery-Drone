import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/piyush/Piyush/ANTIGRAVITY/3/install/quad_mission'
