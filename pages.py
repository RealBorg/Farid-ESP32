"""Shared OLED/HTTP page registry. Stable internal page IDs."""
PAGES = (
    ('TIME', '/time', '/time.json'),
    ('SYS STAT', '/sys_stat', '/sys_stat.json'),
    ('LORA', '/lora', '/lora.json'),
    ('LORA STAT', '/lora_stat', '/lora_stat.json'),
    ('NAV', '/nav', '/nav.json'),
    ('NAV ECEF', '/nav_ecef', '/nav_ecef.json'),
    ('NAV STAT', '/nav_stat', '/nav_stat.json'),
    ('NAV SKY', '/nav_sky', '/nav_sky.json'),
    ('ASTRO SUN', '/astro_sun', '/astro_sun.json'),
    ('NAV TRACK', '/nav_track', '/nav_track.csv'),
    ('SYS STAT 2', '/sys_stat_2', '/sys_stat_2.json'),
    ('TIME STAT', '/time_stat', '/time_stat.json'),
    ('SYS LOG', '/sys_log', '/sys_log.json'),
    ('ASTRO MOON', '/astro_moon', '/astro_moon.json'),
    ('NAV ECI', '/nav_eci', '/nav_eci.json'),
)
PAGE_ORDER = (1,12,2,11,13,3,4,5,6,15,7,8,10,9,14)
TITLES = tuple(p[0] for p in PAGES)
HTML_ROUTES = {p[1].encode():i+1 for i,p in enumerate(PAGES)}
HTML_ROUTES[b'/'] = 1
JSON_PATHS = tuple(p[2] for p in PAGES if p[2].endswith('.json')) + ('/gnss.json','/sys_perf.json')
JSON_ROUTES = tuple(p.encode() for p in JSON_PATHS)
CSV_ROUTES = (b'/nav_track.csv',b'/nav_track.cvs')
