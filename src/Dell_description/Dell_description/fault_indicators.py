"""Resolve the fault indicator map against the generated rack SDF."""

from pathlib import Path
from xml.etree import ElementTree as ET

import yaml


def add_fault_indicator_plugin(world, config_path):
    """Add one world plugin with literal Gazebo targets for every chassis."""
    with config_path.open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    additional_parts = config.get('additional_parts', {})

    models = {}
    for model in world.findall('model'):
        models.setdefault(model.get('name'), []).append(model)

    plugin = ET.Element(
        'plugin', name='fault_indicators', filename='libfault_indicators.so'
    )
    seen_targets = set()
    for rack, model_name in config['models'].items():
        instances = models.get(model_name, [])
        if len(instances) > 1:
            raise ValueError(f'Duplicate Gazebo rack model: {model_name}')

        for chassis, (prefix, offset) in config['chassis'].items():
            server_id = f'rack_{rack}_server_{chassis}'
            indicators = chassis_indicators(config, prefix, offset)
            for indicator_id, (link, visual, mesh_stem) in indicators.items():
                triple = (model_name, link, visual)
                if triple in seen_targets:
                    raise ValueError(f'Duplicate fault target: {"::".join(triple)}')
                seen_targets.add(triple)

                if instances:
                    matches = instances[0].findall(
                        f"link[@name='{link}']/visual[@name='{visual}']"
                    )
                    if len(matches) != 1 or Path(
                        matches[0].findtext('geometry/mesh/uri', '')
                    ).name != f'{mesh_stem}.stl':
                        raise ValueError(
                            f'{server_id}/{indicator_id}: expected '
                            f'{"::".join(triple)} on {mesh_stem}.stl'
                        )

            for primary, parts in additional_parts.items():
                if primary not in indicators or any(part not in indicators for part in parts):
                    raise ValueError(f'{server_id}: unknown indicator in group {primary}')
                if len({primary, *parts}) != len(parts) + 1:
                    raise ValueError(f'{server_id}: duplicate indicator in group {primary}')

            for indicator_id in indicators:
                for part in (indicator_id, *additional_parts.get(indicator_id, ())):
                    link, visual, _ = indicators[part]
                    target = ET.SubElement(plugin, 'target')
                    for key, value in (
                        ('server_id', server_id), ('indicator_id', indicator_id),
                        ('model', model_name), ('link', link), ('visual', visual),
                    ):
                        ET.SubElement(target, key).text = value

    world.append(plugin)


def chassis_indicators(config, prefix, offset):
    """Expand the panel and drive indicator names for a single chassis."""
    panel_link = config['panel_link']
    indicators = {}
    for indicator_id, (part, suffix) in config['panel'].items():
        visual = config['panel_visual'].format(
            link=panel_link, prefix=prefix, part=part, suffix=offset + suffix
        )
        indicators[indicator_id] = (panel_link, visual, part)

    hdd = config['hdd']
    for bay in hdd['bays']:
        indicator_id = hdd['indicator'].format(bay=bay)
        link = hdd['link'].format(prefix=prefix, bay=bay)
        visual = hdd['visual'].format(link=link, prefix=prefix, bay=bay)
        if indicator_id in indicators:
            raise ValueError(f'Duplicate indicator ID for {prefix}: {indicator_id}')
        indicators[indicator_id] = (link, visual, f'hdd_health_{bay}')
    return indicators
