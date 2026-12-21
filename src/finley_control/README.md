# IKPY

In order to run IKPY, the ikpy library must be installed
    https://github.com/Phylliade/ikpy

pip install will not work with ROS2 Jazzy!

Instead:
Create a virtual environment using the following command (make sure it is created in directory above your ROS2 workspace; such as home):
	
	python3 -m venv --system-site-packages ~/ikpy-env
	
Install IKPY to the virtual env:
	
	pip install ikpy
	
Activate the virtual environment:
	
	source ~/ikpy-env/bin/activate

prompt should look something like this after activating: 
	
	(ikpy-env) tim-galica@tim-galica-Inspiron-16-7640-2-in-1:~/MQP$ 	
	
Run any IKPY dependent ROS2 nodes from the active virtual environment terminal
	Ex: 
	
	(ikpy-env) tim-galica@tim-galica-Inspiron-16-7640-2-in-1:~/MQP$ ros2 run finley_control ik_solver.py
