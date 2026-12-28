// Small line drawings of the parts (the asset library's, by name, else by kind) and of a robot, to find one at a glance: the Layout tab's tiles,
// Explore's rows. Drawn on a 24 by 24 grid in the text's colour; the category's colour comes from the class (ic-conveyor, ic-sensor, ...).
"use strict";

const IC_LEGS = "M6 15v5M18 15v5";
const ICONS = {
  robot: "M4 21h9M6 21v-3h5v3M8.500 18V11M8.500 11L15 6M15 6l4 4M19 10v3M17 13h4M17 13v2.500M21 13v2.500M8.500 9.500a1.500 1.500 0 1 0 0 3 1.500 1.500 0 1 0 0-3M15 4.500a1.500 1.500 0 1 0 0 3 1.500 1.500 0 1 0 0-3",
  belt_conveyor: `M5 9h14a3 3 0 0 1 0 6H5a3 3 0 0 1 0-6${IC_LEGS}M8 5.500h7M13 3.500l2 2-2 2`,
  roller_conveyor: `M2 9h20M2 15h20M5 10.500a1.500 1.500 0 1 0 0 3 1.500 1.500 0 1 0 0-3M9.700 10.500a1.500 1.500 0 1 0 0 3 1.500 1.500 0 1 0 0-3M14.300 10.500a1.500 1.500 0 1 0 0 3 1.500 1.500 0 1 0 0-3M19 10.500a1.500 1.500 0 1 0 0 3 1.500 1.500 0 1 0 0-3${IC_LEGS}`,
  curved_belt_90: "M3 5a16 16 0 0 1 16 16M3 13a8 8 0 0 1 8 8M3 5v8M11 21h8M7 9.200a12 12 0 0 1 7.500 7M14.800 13l-.300 3.200-3-.900",
  curved_roller_90: "M3 5a16 16 0 0 1 16 16M3 13a8 8 0 0 1 8 8M3 5v8M11 21h8M6 13.600L9 6.200M8.700 15.300l5.600-5.600M10.400 18l7.400-3",
  polygon_belt: "M3 19h18L12 5zM8 16h7M13 14l2 2-2 2",
  pusher_diverter: "M2 5h20M2 12h20M9 12v5M15 12v5M7 17h10M12 17v4M12 10.500v-4M10 8l2-2 2 2",
  wheel_sorter: "M3 4h18v16H3zM8 7.500a2 2 0 1 0 0 4 2 2 0 1 0 0-4M16 7.500a2 2 0 1 0 0 4 2 2 0 1 0 0-4M8 13.500a2 2 0 1 0 0 4 2 2 0 1 0 0-4M16 13.500a2 2 0 1 0 0 4 2 2 0 1 0 0-4M7 10.500l2-2M15 10.500l2-2M7 16.500l2-2M15 16.500l2-2",
  elevator_2_levels: "M5 2v20M19 2v20M5 7h14M5 17h14M12 9v6M10 10.500L12 8.500l2 2M10 13.500l2 2 2-2",
  chute_bin: "M4 8h16l-2 13H6zM12 2v8M9.500 7.500L12 10l2.500-2.500",
  chute_slide: "M3 4l14 12h4M3 9l12 11h6M3 4v5M21 16v4M9 4h4v4",
  parcel_source: "M4 8l8-4 8 4v9l-8 4-8-4zM4 8l8 4 8-4M12 12v9M8 6l8 4",
  pallet_stack: "M3 17h18M3 21h18M5 17v4M12 17v4M19 17v4M5 10h7v7H5zM12 10h7v7h-7zM8.500 3h7v7h-7z",
  control_panel: "M4 4h16v13H4zM12 17v4M8 21h8M8 8.500a1.200 1.200 0 1 0 0 2.400 1.200 1.200 0 1 0 0-2.400M12 8.500a1.200 1.200 0 1 0 0 2.400 1.200 1.200 0 1 0 0-2.400M16 8.500a1.200 1.200 0 1 0 0 2.400 1.200 1.200 0 1 0 0-2.400M7 14h10",
  e_stop_station: "M4 12h16v9H4zM9 12V9h6v3M6.500 9a5.500 5 0 0 1 11 0zM8 16.500h8",
  signal_tower: "M8.500 3h7v4.500h-7zM8.500 7.500h7V12h-7zM8.500 12h7v4.500h-7zM12 16.500V21M8 21h8M10 3l0-1h4v1",
  electrical_cabinet: "M5 2h14v19H5zM5 21v1M19 21v1M16 10v3M12.500 6l-3 5h3l-1.500 5",
  safety_fence: "M3 4v17M21 4v17M12 4v17M3 6h18M3 18h18M6 6v12M9 6v12M15 6v12M18 6v12",
  work_table: "M2 8h20v3H2zM4 11v10M20 11v10M4 17h16",
  vision_camera: "M3 7h12v9H3zM15 10l5-2.500v8L15 13M9 9a2.500 2.500 0 1 0 0 5 2.500 2.500 0 1 0 0-5M9 16v5M6 21h6",
  ir_sensor: "M2 8h4v8H2zM18 8h4v8h-4zM7.500 12h2M11 12h2M14.500 12h2",
  laser_banner: "M3 3h3v18H3zM18 3h3v18h-3zM6 6.500h12M6 10.200h12M6 13.800h12M6 17.500h12",
  laser_banner_top: "M3 3h18v3H3zM3 6v15M21 6v15M7 6v12M10.300 6v12M13.700 6v12M17 6v12",
  asset: "M4 8l8-4 8 4v9l-8 4-8-4zM4 8l8 4 8-4M12 12v9",
};
const ICON_OF_KIND = { belt: "belt_conveyor", roller: "roller_conveyor", curved_belt: "curved_belt_90", curved_roller: "curved_roller_90", diverter: "pusher_diverter",
  polygon_belt: "polygon_belt", elevator: "elevator_2_levels", chute: "chute_bin", source: "parcel_source", pallet: "pallet_stack", cabinet: "electrical_cabinet" };

function partIcon(name, kind, cat) {
  const d = ICONS[name] || ICONS[ICON_OF_KIND[kind]] || ICONS[kind] || ICONS.asset;
  const s = document.createElementNS("http://www.w3.org/2000/svg", "svg"), p = document.createElementNS("http://www.w3.org/2000/svg", "path");
  s.setAttribute("viewBox", "0 0 24 24"); s.setAttribute("class", `part-icon ic-${cat || "equipment"}`); s.setAttribute("aria-hidden", "true");
  p.setAttribute("d", d); s.append(p);
  return s;
}
