# README

## Build instructions

Building this project require some more steps than a common STM32CubeIDE
project.

### 1. Submodules

First ensure that the submodules have been downloaded by either cloning with the `--recurse-submodules` flag:

```bash
git clone --recurse-submodules <this_repo_url>
```

Or by calling the following command after having cloned normally (only needs to
be done once).

```bash
git submodule update --init --recursive
```

### 2. Apply our patch

The configuration of the uros is made by applying changes to files in its repository, so to allow us to make these changes without having to fork it (so its easier to update if needed and less maintenance), we apply a patch after it has been pulled. To do this run the following command from the root of this repository.

```bash
python3 -m dev_scripts.build_scripts apply_build_patch
```

### 3. Build the microros library

```bash
python3 -m dev_scripts.build_scripts build_libmicroros
```

### 4. Build the project

You can build your project in the IDE or with the terminal:

```bash
python3 -m dev_scripts.build_scripts ide_build
```

### 5. Run it in the ide

Open the Stm32CubeIde and run the project.


## Old context (To be removed)

O primeiro commit deste repositório, representa o estado total do projeto
(parte do ARM) antes dele ser versionado, com a única diferença sendo este
`README.md`, o `.gitignore` que foram adicionados, e a remoção da pasta `.git`
e `.gitignore` do micro_ros_stm32cubemx_utils (O que força tudo dela a ser
versionado). (Atualização 16/12/2024: Agora este repositório está sendo
versionado como um submódulo). Portanto após o primeiro clone, é necessário
rodar o script apply_patch.sh da seguinte forma

```bash
sh dev_scripts/apply_patch.sh
```

Isso está sendo feito para manter um histórico completo do projeto, pelo menos
desde quando se tem certeza de que ele funciona.

Ele provavelmente será reposto por um novo repositório sem a bagagem de código
legado.

## Docker

Este projeto utiliza o docker para gerar a biblioteca do microros, esse passo
só precisa ser executado apenas uma vez após o download.

Para mais instruções tanto para Windows e Linux veja: [instruções
docker](docs/docker.md).

## Problemas

* O comando do docker não está configurado para rodar, por enquanto ele está
  como na região de descrição ![Imagem da
  configuração](docs/img/docker_problem_CubeIDE.png)
* Se por alguma razão o projeto falha ao se rodar o build, rodar um clean antes do
  build corrige o problema.
* Os arquivos `colcon.meta` provenientes da geração do microros precisam ter o
  número de publishers alterado para este projeto, caso contrário o firmware
  irá crashar. Isso pode ser um problema para upgrades de versões no futuro.
* É improvável disso vir a ser um problema no futuro, mas devido a mudanças nos
  scripts de geração automática do microros, o nome do projeto não pode ter
  espaços, isso já foi tratado no projeto atual.
