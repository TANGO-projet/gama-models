/**
* Name: NagelSchreckenberg
* Description: GAMA implementation of the Nagel-Schreckenberg model for traffic jams creation.
* Author: baptiste lesquoy
* Tags: Mobility, Driving, Cellular Automata
*/
model NagelSchreckenberg

global torus:true {
	
	int max_velocity <- 5;
	int highway_width <- 200;
	int highway_lanes <- 3;
	float slow_down_proba <- 0.2 min:0.0 max:1.0;
	int nb_cars <- 1 min:1 max:highway_width;
	
	init {
		loop lane over:range(highway_lanes-1){
			loop idx over:sample(range(highway_width-1), nb_cars, false) {
				highway[idx, lane].isOccupied <- true;
				highway[idx, lane].tmp_occupied <- true;
				highway[idx, lane].color <- #red;
			}			
		}
	}
	
	reflex update_cars{
		ask highway{
			velocity <- tmp_velocity;
			isOccupied <- tmp_occupied;
			color <- getColor();
		}
	}
}

grid highway height:highway_lanes width:highway_width parallel:true{
	
	// General grid parameters
	bool isOccupied; // True if a car occupies this cell at a given cycle
	rgb color <- getColor();
	
	// Car parameters and dynamics
	int velocity <- 0;
	
	int tmp_velocity;
	bool tmp_occupied;
	
	reflex dynamics when:isOccupied {
		
		tmp_velocity <- velocity;// we need to work with buffer values because of the execution order
		tmp_occupied <- true;
		
		// First accelerate if possible
		if tmp_velocity < max_velocity {
			tmp_velocity <- tmp_velocity + 1;
		}
		
		// Then clamping the speed: velocity = #cells reached at next step, we clamp to avoid 
		// colliding with a car in front of us
		loop i from:1 to:tmp_velocity{
			if highway[(grid_x + i) mod highway_width, grid_y].isOccupied {
				tmp_velocity <- i - 1;
				break;
			}
		}
		
		// Random slow down
		if tmp_velocity > 1 and flip(slow_down_proba) {
			tmp_velocity <- tmp_velocity - 1;
		}
		
		// Moving the car
		tmp_occupied <- false;
		ask highway[(grid_x + tmp_velocity) mod highway_width, grid_y]{
			tmp_velocity <- myself.tmp_velocity;
			tmp_occupied <- true;
		}
	}
	
	rgb getColor(){
		return isOccupied ? #red : #white;
	}
}

experiment drive {
	
	parameter "Number of lanes" var:highway_lanes;
	parameter "Number of cells per lane" var:highway_width;
	parameter "Probability of slowing down" var: slow_down_proba;
	parameter "Number of cars per lane" var:nb_cars;
	parameter "Maximum velocity" var: max_velocity;
	
	output{
		display main background:#black type:3d axes:false antialias:false{
			grid highway border:#black;
		}
	}
}
