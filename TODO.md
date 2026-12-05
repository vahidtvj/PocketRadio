Agent ignore these unless told explicitly to solve these issues.

- headphone detect sets the correct volume (correct behavior). if volume is changed it will write to NVS after a while meaning if headphone unplugged and plugged before that the old value is applied until nvs updated. Fix: if light sleep allows, have a variable to hold both nvs values for volume which get updated immidite but write to nvs after a while.
