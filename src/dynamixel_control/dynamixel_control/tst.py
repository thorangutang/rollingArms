def __init__(self):
    super().__init__('motor_control_node')
    
    # ... (Dynamixel SDK initialization code)

    # Dynamixel settings for four motors
    self.motors = [
        {'id': 1, 'target_topic': '/motor1/target', 'speed_topic': '/motor1/speed', 'acceleration_topic': '/motor1/acceleration', 'torque_topic': '/motor1/torque'},
        {'id': 2, 'target_topic': '/motor2/target', 'speed_topic': '/motor2/speed', 'acceleration_topic': '/motor2/acceleration', 'torque_topic': '/motor2/torque'},
        {'id': 3, 'target_topic': '/motor3/target', 'speed_topic': '/motor3/speed', 'acceleration_topic': '/motor3/acceleration', 'torque_topic': '/motor3/torque'},
        {'id': 4, 'target_topic': '/motor4/target', 'speed_topic': '/motor4/speed', 'acceleration_topic': '/motor4/acceleration', 'torque_topic': '/motor4/torque'},
    ]
    
    # Publish positions to the ros graph
    self.position_publishers = {}
    for motor in self.motors:
        position_topic = f'/motor{motor["id"]}/position'
        self.position_publishers[motor['id']] = self.create_publisher(Int32, position_topic, 10)
    
    # Declare parameters
    self.declare_parameter(
        'reporting_rate', 
        20.0,  # Default to 20Hz (50ms)
        ParameterDescriptor(description='Reporting rate in Hz for motor positions')
    )
    
    for motor in self.motors:
        motor_id = motor['id']
        self.declare_parameter(
            f'position_p_gain_motor{motor_id}', 
            800,  # Default value, adjust as needed
            ParameterDescriptor(description=f'Position P gain for motor {motor_id}')
        )
    
    # Create a timer with the initial rate
    self.reporting_timer = self.create_timer(1.0 / self.get_parameter('reporting_rate').value, self.report_positions)

    # Add a parameter callback
    self.add_on_set_parameters_callback(self.parameter_callback)
    
    # Initialize motors and subscribe to topics
    for motor in self.motors:
        motor_id = motor['id']
        self.enable_torque(motor_id)
        self.initialize_and_set_speed(motor_id, INITIAL_DXL_SPEED)
        self.initialize_and_set_acceleration(motor_id, INITIAL_DXL_ACCELERATION)
        initial_p_gain = self.get_parameter(f'position_p_gain_motor{motor_id}').value
        self.set_position_p_gain(motor_id, initial_p_gain)

        # Subscribe to target position, speed, acceleration, and torque for each motor
        self.create_subscription(Int32, motor['target_topic'], lambda msg, motor_id=motor_id: self.target_callback(msg, motor_id), 10)
        self.create_subscription(Int32, motor['speed_topic'], lambda msg, motor_id=motor_id: self.speed_callback(msg, motor_id), 10)
        self.create_subscription(Int32, motor['acceleration_topic'], lambda msg, motor_id=motor_id: self.acceleration_callback(msg, motor_id), 10)
        self.create_subscription(Int32, motor['torque_topic'], lambda msg, motor_id=motor_id: self.torque_callback(msg, motor_id), 10)