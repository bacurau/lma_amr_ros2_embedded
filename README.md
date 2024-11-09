# README

O primeiro commit deste repositório, representa o estado total do projeto (parte do ARM) antes dele ser versionado, com a única diferença sendo este `README.md`, o `.gitignore` que foram adicionados, e a remoção da pasta `.git` e `.gitignore` do micro_ros_stm32cubemx_utils (O que força tudo dela a ser versionado).

Isso está sendo feito para manter um histórico completo do projeto, pelo menos desde quando se tem certeza de que ele funciona.

Ele provavelmente será reposto por um novo repositório sem a bagagem de código legado.

## Problemas

* O `micro_ros_stm32cubemx_utils` está sendo versionado por inteiro externamente, é de se esperar que eventualmente ele seja um submódulo do git.
* O comando do docker não está configurado para rodar, por enquanto ele está como na região de descrição ![Imagem da configuração](img/docker_problem_CubeIDE.png)
* Por alguma razão o projeto falha ao se rodar o build, rodar um clean antes do build corrige o problema.

* Os arquivos `colcon.meta` provenientes da geração do microros precisam ter o número de publishers alterado para este projeto, caso contrário o firmware irá crashar. Isso pode ser um problema para upgrades de versões no futuro.

* É improvável disso vir a ser um problema no futuro, mas devido a mudanças nos scripts de geração autpmática do microros, o nome do projeto não pode ter espaços, isso já foi tratado no projeto atual.

## Workarounds para rodar no linux

Caso você esteja rodando o CubeIDE pelo Linux, e ele tenha sido instalado pelo flatpak, o seguinte workaround será necessário.

1. É necessário adicionar `export PATH="${PATH}:/run/host/usr/bin" &&`, ao comando do docker, ficando:

    ``` bash
    export PATH="${PATH}:/run/host/usr/bin" && docker pull microros/micro_ros_static_library_builder:foxy && docker run --rm -v ${workspace_loc:/${ProjName}}:/project --env MICROROS_LIBRARY_FOLDER=micro_ros_stm32cubemx_utils/microros_static_library_ide microros/micro_ros_static_library_builder:foxy
    ```

    Isso potencialmente pode ser adicionado permanentemente ao projeto, é improvável que afete o build no Windows, mas é necessário testar.
    [fonte](https://www.reddit.com/r/flatpak/comments/lm2lln/vscode_cant_access_usrbin_despite_access_granted/).

2. Utilizando o programa `flatseal`, é necessário fornecer o acesso ao CubeIDE ao arquivo: `/run/docker.sock`, e as seguintes permissões: `all system files` e `all system libraries, executables and static data`. Não tenho certeza se os dois são necessários, talvez só um seja suficiente.

    ![Imagem do flatseal](img/flatpak_workaround.png)

    [fonte](https://github.com/flathub/com.visualstudio.code/issues/55).

3. Caso vá rodar o docker, rode o seguinte commando antes do build:

``` bash
chmod +x micro_ros_stm32cubemx_utils/microros_static_library_ide/library_generation/library_generation.sh
```

Não sei se isso será necessário sempre, isso potencialmente se deve ao fato de que o arquivo foi armazenado em um sistema NTFS que não tem o mesmo tipo de permissões que o Linux.
