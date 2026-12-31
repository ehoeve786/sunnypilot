# Route from Home Assistant

Hands the car's destination to the comma, for a car that is in Home Assistant already (here through the Tessie integration).
The comma gets a link to one encrypted file and nothing else: no Home Assistant, Tessie or Tesla login.

1. Copy `comma_route.py` to Home Assistant's `/config` folder, and make a folder `/config/www` if there isn't one.
2. Put `https://<your Home Assistant address>/local/<long random name>#<key>` in `/config/comma_route.link`. The key is 16 random bytes:
   `python3 -c "import secrets; print(secrets.token_urlsafe(16))"`. The random name can be made the same way.
3. Add this to `configuration.yaml` and restart Home Assistant:

   ```yaml
   shell_command:
     comma_route: "python3 /config/comma_route.py {{ latitude }} {{ longitude }}"
   ```

4. Add this automation, with your car's route tracker:

   ```yaml
   alias: Destination for the comma
   mode: queued
   triggers:
     - trigger: state
       entity_id: device_tracker.my_car_route
     - trigger: time_pattern
       minutes: "*"
   conditions:
     - "{{ states('device_tracker.my_car_route') != 'unavailable' }}"
   actions:
     - action: shell_command.comma_route
       data:
         latitude: "{{ state_attr('device_tracker.my_car_route', 'latitude') }}"
         longitude: "{{ state_attr('device_tracker.my_car_route', 'longitude') }}"
   ```

5. On the comma, turn on Settings > Vehicle > Route From Home Assistant and enter the same link under Home Link.
