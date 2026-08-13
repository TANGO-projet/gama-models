/**
* Name: IDM
* Based on the internal empty template. 
* Author: Baptiste Lesquoy
* Tags: 
*/


model IDM


global {
	
	float step <- 0.1#s;
 	geometry shape <- rectangle(15#m, 15#m);
 	float circle_radius <- 3#m;
 	point master_init_location;
 	int nb_followers <- 20;
 	float perturbation_probability <- 0.0;
 	float perturbation_duration  <- 2#s;
	float perturbation_power <- 0.3;
	
	
	float follower_wanted_speed 		<- 0.2#m/#s;
	float follower_max_comfortable_acc 	<- 0.10 #m/#s/#s;
	float follower_max_comfortable_dec 	<- 0.15 #m/#s/#s;
	float follow_up_time_wanted 		<- 1.5#s;
	float follower_min_stopped_dist 	<- 0.01 #m;
	float follower_delta <- 4.0; // how much we want to reach desired_speed
	
	
	init {
		create platoon_master {
			location <- {6, 3};
			x <- location.x;
			y <- location.y;
			master_init_location <- location;
		}
//		int i <- 1;
		loop i from:1 to: nb_followers {
			create alphabot{
				location <- {master_init_location.x - master_init_location.x/nb_followers * i, 3};
				x <- location.x;
				y <- location.y;
				if i = 1 {
					to_follow <- first(platoon_master);
				}
				else{
					to_follow <- alphabot[length(alphabot)-2];
				}
			}
		}
	}
}


species moving_bot {
	
	float x;
	float y;
	float t;
	float theta;
	float v;	
	float omega;
	
	float bot_radius <- 0.075#m;
	geometry shape <- circle(bot_radius);
	rgb color <- #green;
	
	equation kinematic {
		diff(x, t) 		= v * cos_rad(theta);
		diff(y, t) 		= v * sin_rad(theta);
		diff(theta, t) 	= omega;
	}
	
	reflex actually_move{
		x <- location.x;
		y <- location.y;
		solve kinematic method:#Euler step_size: step;		
		location <- {x,y};
	}
	
	aspect default {
		draw shape color:color at:location;
		draw line(location, {location.x + 1.3 * bot_radius * cos_rad(theta), location.y + 1.3 * bot_radius * sin_rad(theta)}) color:#black;
	}
}

species alphabot parent:moving_bot{

	float acc_max 	<-100; //TODO: to define
	float speed_max <-100; //TODO: to define
	
	rgb color <- process_color() update:process_color();

	moving_bot to_follow;
	
	
	rgb process_color(){
		rgb base_color <- #blue;
		rgb to_color <- #purple;
		list<float> hsb_base <- to_hsb(base_color);
//		list<float> hsb_to<- to_hsb(to_color);
//		list<float> diff <- [];
//		loop i from:0 to:2 {
//			diff <+ hsb_to[i] - hsb_base[i];
//		}
		float alpha <- (follower_wanted_speed - v) / follower_wanted_speed;
//		return hsb(hsb_base[0] + alpha * diff[0], hsb_base[1] + alpha * diff[1], hsb_base[2] + alpha * diff[2], 1.0);
		return hsb(hsb_base[0], hsb_base[1], 2*alpha);
	}

	float safety_distance(float current_speed, float speed_diff){
		return follower_min_stopped_dist + current_speed * follow_up_time_wanted + (current_speed * speed_diff)/(2*sqrt(follower_max_comfortable_acc * follower_max_comfortable_dec));
	}
	
	equation idm {
		diff(v, t) = follower_max_comfortable_acc * ( 1 - (v/follower_wanted_speed)^follower_delta - (safety_distance(v,to_follow.v-v)/distance_to(self, to_follow) )^2);
	}

	float better_mod(float a, float base) {
		return a - floor(a/base) * base;
	}
	reflex move {
		do update_real_state();
		float theta_target <- atan2_rad(to_follow.y - y, to_follow.x - x);
		float theta_error <- atan2_rad(sin_rad(theta_target - theta), cos_rad(theta_target - theta)); // To stay in the -pi/pi range and get the smaller angle
		omega <- theta_error/step; //normalised with integration step so it's instantly corrected
//		write "position: " + x + " " + y + " to_follow: " + to_follow.x + " " + to_follow.y + " theta: " + theta + " omega: " + omega;
		solve idm method:#Euler step_size: step;
	}
	
	action update_real_state(){
		//TODO: ask ros the real state of the robot
	}
	
	
}


species platoon_master parent:moving_bot{

	rgb color <- #red;	
	float v <- 0.1#m/#s;
	float aimed_speed <- 0.1#m/#s;
	
	float perturbation_start <- -1.0;
	
	
	reflex move_head {
		omega <- v/circle_radius;
	}
	
	reflex perturbation{
		if perturbation_start < 0 {
			if flip(perturbation_probability) {
//				write "perturbated at cycle: " + cycle;
				v <- v - perturbation_power * v;
				perturbation_start <- time;
			}
		}
		else if time - perturbation_start >= perturbation_duration { // restoration
			v <- aimed_speed;
			perturbation_start <- -1.0;
		}
	}
	
}




experiment ex{
	
	float maximum_cycle_duration <- 0.01#s;
	float minimum_cycle_duration <- 0.01#s;
	
	category "Leader" color:#red expanded:true;
	category "Followers" color:#blue expanded:true;
	
	parameter "Perturbation probability" var:perturbation_probability min:0.0 max:1.0 category: "Leader";
	parameter "Perturbation duration" var:perturbation_duration min:step max:5.0 category: "Leader" unit:"s";
	parameter "Perturbation power" var:perturbation_power min:0.0 max:1.0 category: "Leader";
	
	
	parameter "Wanted speed" var:follower_wanted_speed min:0.0 category:"Followers";
	parameter "Max comfortable acceleration" var:follower_max_comfortable_acc category:"Followers";
	parameter "Max comfortable deceleration" var:follower_max_comfortable_dec category:"Followers";
	parameter "Wanted time to catch up" var:follow_up_time_wanted category:"Followers";
	parameter "Min distance when stopped" var:follower_min_stopped_dist category:"Followers";
	parameter "Delta" var:follower_delta category:"Followers";

	

	
	output {
		display main type:3d axes:false{
			camera 'default' location: {4.9524,5.9958,9.7265} target: {4.9524,5.9957,0.0};
			graphics "circle" {
				draw circle(circle_radius) at:master_init_location + {0, circle_radius} color:#green wireframe:true;
//				draw line({0, first(platoon_master).y}, {world.shape.width, first(platoon_master).y}) color:#black;
			}
			species platoon_master;
			species alphabot;
		}
	}
}
