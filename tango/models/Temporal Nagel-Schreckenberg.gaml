/**
* Name: TemporalNagelSchreckenberg
* Description: Another way to visualize the evolution of the Nagel-Schreckenberg model over time
* Author: Baptiste Lesquoy
* Tags: Mobility, Driving, Cellular Automata
*/


model TemporalNagelSchreckenberg

import 'Nagel-Schreckenberg.gaml'

global{
	
	int studied_duration <- 100 min:1;
	// In this version we have to force the original model to work on 1 lane only
	int highway_lanes <- 1;

	
	reflex update_data{
		// We get the current state of the highway and insert it in our grid at the right line
		loop i over:range(highway_width - 1) {
			time_evolution[i, cycle].isOccupied <- highway[i, 0].isOccupied;
		}
	}
	
	reflex history_filled when:(cycle + 1) mod studied_duration = 0 {
		do pause();
	}
}

grid time_evolution height: studied_duration width:highway_width {
	bool isOccupied <- false;
	rgb color <- isOccupied ? #black : #white update: isOccupied ? #black : #white;
}

experiment "Time evolution" {
	parameter "Displayed duration" var:studied_duration;
	output{
		display main type:2d antialias:false{
			grid time_evolution;
		}
	}
}