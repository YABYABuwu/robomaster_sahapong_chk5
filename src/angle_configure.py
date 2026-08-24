import time

class AngleConfigure :

    def __init__(self, ep_robot, sensor, tolerance, pid_z):

        self.chassis = ep_robot.chassis

        self.sensor = sensor

        self.tolerance = tolerance

        self.pid_z = pid_z
        

    def compute(self, IsWallLeft, IsWallRight) :

        if IsWallLeft :

            prev_time = time.time()

            while True:
                now = time.time()
                dt = now - prev_time
                prev_time = now
                if dt <= 0:
                    dt = 0.01

                # Calculate Euclidean distance to the target point
                lf = self.sensor.get_distance(1,2)
                lb = self.sensor.get_distance(1,1)

                if lf == None :
                    print("turn left")

                    self.chassis.move(x = 0, y = 0, z = 30, z_speed = 45).wait_for_completed()
                    continue

                elif lb == None :
                    print("turn right")
                
                    self.chassis.move(x = 0, y = 0, z = -30, z_speed = 45).wait_for_completed()
                    continue
                
                

                
                error = lf - lb
                print(f"lf = {lf} lb = {lb} Error: {error:.3f} m")


                

                # Check if waypoint is reached
                if -self.tolerance < error < self.tolerance:
                    print(f"\nWaypoint Reached! Final Error: {error:.3f} m")
                
                    self.chassis.drive_speed(x=0, y=0, z=0)
                    time.sleep(0.5)  # Pause at corner to let chassis settle
                    break

                # Compute simultaneous velocity commands
            
                vz_cmd = self.pid_z.compute(setpoint=0, measurement=error, dt=dt)

                # Send combined directional speed commands to the chassis
                self.chassis.drive_speed(x=0, y=0, z=vz_cmd)
                print(f"drive {vz_cmd}")


        elif IsWallRight :
        
                    prev_time = time.time()
                    
                    while True:
                        now = time.time()
                        dt = now - prev_time
                        prev_time = now
                        if dt <= 0:
                            dt = 0.01
        
                        # Calculate Euclidean distance to the target point
                        rf = self.sensor.get_distance(3,1)
                        rb = self.sensor.get_distance(3,2)
        
                        if rf == None :
                            print("turn right")
        
                            self.chassis.move(x = 0, y = 0, z = -30, z_speed = 45).wait_for_completed()
                            continue
        
                        elif rb == None :
                            print("turn left")
                        
                            self.chassis.move(x = 0, y = 0, z = 30, z_speed = 45).wait_for_completed()
                            continue
                        
                        
        
                        
                        error = rf - rb
                        print(f"rf = {rf} rb = {rb} Error: {error:.3f} m")
        
        
                        
        
                        # Check if waypoint is reached
                        if -self.tolerance < error < self.tolerance:
                            print(f"\nWaypoint Reached! Final Error: {error:.3f} m")
                        
                            self.chassis.drive_speed(x=0, y=0, z=0)
                            time.sleep(0.5)  # Pause at corner to let chassis settle
                            break
        
                        # Compute simultaneous velocity commands
                    
                        vz_cmd = self.pid_z.compute(setpoint=0, measurement=error, dt=dt)
        
                        # Send combined directional speed commands to the chassis
                        self.chassis.drive_speed(x=0, y=0, z=-vz_cmd)
                        print(f"drive {vz_cmd}")


            

        



    

    
